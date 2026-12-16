#!/usr/bin/env python3
"""Capture typed planner diagnostics in isolated, seeded planning-only processes."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time

from run_mtc_plan_smoke import RUNTIME_PACKAGES, SOURCE_FILES, extract_result, result_errors, runtime_package_versions
from panda_manipulation.conditioning_fixtures import JOINT_FIXTURES, joint_fixture, fixture_result_errors


ROOT = Path(__file__).resolve().parents[1]
SOURCES = [
    'scripts/run_conditioned_ompl_smoke.py',
    'src/panda_manipulation/panda_manipulation/conditioning_fixtures.py',
    'src/panda_manipulation_cpp/src/conditioned_ompl_planner.cpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_policy.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_chain.hpp',
    'src/panda_manipulation_cpp/src/conditioning_chain.cpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/feasible_first.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/staged_metric.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_cache.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_robot_state.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_quadrature.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_reference.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/conditioning_trajectory_metrics.hpp',
    'src/panda_manipulation_cpp/include/panda_manipulation_cpp/trajectory_quality.hpp',
    'src/panda_manipulation_cpp/src/trajectory_quality.cpp',
    'src/panda_manipulation_cpp/msg/ConditionedPlanReport.msg',
    'src/panda_manipulation_cpp/conditioned_ompl_plugin.xml',
    'src/panda_manipulation_cpp/src/mtc_plan_smoke.cpp',
    'src/panda_manipulation_cpp/CMakeLists.txt',
    'src/panda_manipulation_cpp/package.xml',
    'src/panda_manipulation/launch/mtc_plan_smoke.launch.py',
]


def cache_errors(report, expected_capacity=None):
    keys = ('metric_cache_capacity', 'metric_cache_entries', 'metric_cache_hits',
            'metric_computations', 'metric_cache_evictions', 'metric_invalid_inputs',
            'metric_cache_parity_checks', 'metric_cache_parity_failures', 'search_metric_evaluations')
    if type(report.get('metric_cache_schema_version')) is not int or report['metric_cache_schema_version'] != 1:
        return ['missing metric cache schema']
    if any(type(report.get(key)) is not int or report[key] < 0 for key in keys):
        return ['cache counters are missing, negative or not integers']
    errors = []
    capacity = report['metric_cache_capacity']
    if capacity > 32768 or report['metric_cache_entries'] > capacity:
        errors.append('cache memory count exceeds capacity bound')
    if expected_capacity is not None and capacity != expected_capacity:
        errors.append('effective cache capacity differs from request')
    if report['metric_cache_hits'] + report['metric_computations'] + report['metric_invalid_inputs'] != report['search_metric_evaluations']:
        errors.append('cache counters do not conserve metric invocations')
    if capacity == 0 and any(report[key] for key in ('metric_cache_entries', 'metric_cache_hits', 'metric_cache_evictions',
                                                   'metric_cache_parity_checks', 'metric_cache_parity_failures')):
        errors.append('disabled cache has cache activity')
    if report['metric_cache_parity_checks'] != report['metric_cache_hits'] // 256:
        errors.append('cache hit parity sampling is incomplete')
    if report['metric_cache_parity_failures']:
        errors.append('metric cache parity violation')
    return errors


def single_copy_errors(report, expected_enabled):
    if (type(report.get('state_evaluation_schema_version')) is not int or
            report['state_evaluation_schema_version'] != 1 or type(report.get('single_copy_evaluation')) is not bool):
        return ['missing single-copy evaluation schema']
    keys = ('single_copy_computations', 'single_copy_parity_checks', 'single_copy_parity_failures')
    if any(type(report.get(key)) is not int or report[key] < 0 for key in keys):
        return ['single-copy counters missing or invalid']
    errors = []
    if report['single_copy_evaluation'] is not expected_enabled:
        errors.append('effective single-copy mode differs from request')
    if not report['single_copy_evaluation'] and any(report[key] for key in keys):
        errors.append('disabled single-copy mode has activity')
    if report['single_copy_evaluation']:
        if report.get('metric_cache_capacity') != 0 or report['single_copy_computations'] != report.get('metric_computations'):
            errors.append('single-copy computations do not cover uncached work')
        if report['single_copy_parity_checks'] != report['single_copy_computations'] // 256:
            errors.append('single-copy parity sampling incomplete')
    if report['single_copy_parity_failures']:
        errors.append('single-copy parity violation')
    return errors


def integration_errors(report, expected_enabled):
    if (type(report.get('integration_schema_version')) is not int or report['integration_schema_version'] != 1 or
            type(report.get('adaptive_cost_integration')) is not bool):
        return ['missing adaptive integration schema']
    keys = ('integration_edges', 'integration_samples', 'integration_rejections')
    if any(type(report.get(key)) is not int or report[key] < 0 for key in keys):
        return ['integration counters missing or invalid']
    errors = []
    if type(report.get('quadrature_boost_version')) is not int or report['quadrature_boost_version'] < 100000:
        errors.append('compiled Boost version is missing or invalid')
    if report['adaptive_cost_integration'] is not expected_enabled:
        errors.append('effective adaptive integration differs from request')
    relative = report.get('integration_max_accepted_relative_error')
    if type(relative) not in (int, float) or not math.isfinite(relative) or not 0 <= relative <= 0.001:
        errors.append('accepted integration error estimate missing or exceeds tolerance')
    edges, samples, rejected = (report[key] for key in keys)
    if rejected > edges or samples > 227 * edges or samples < 2 * (edges - rejected):
        errors.append('integration counts violate bounded edge evaluation')
    cost_calls = report.get('search_cost_evaluations')
    if type(cost_calls) is not int or cost_calls < samples:
        errors.append('integration samples are not covered by state-cost callbacks')
    if not report['adaptive_cost_integration'] and (any(report[key] for key in keys) or relative != 0):
        errors.append('disabled integration has activity')
    if report['adaptive_cost_integration']:
        if (report.get('objective_enabled') is not True or report.get('metric_cache_capacity') != 0 or
                report.get('single_copy_evaluation') is not False):
            errors.append('adaptive integration is not isolated from other modes')
        if report.get('success') is True and edges == rejected:
            errors.append('successful adaptive report has no integrated edges')
    return errors


def reference_errors(report, expected_enabled):
    flags = ('reference_audit_enabled', 'reference_audit_performed', 'reference_audit_passed')
    if (type(report.get('reference_schema_version')) is not int or report['reference_schema_version'] != 1 or
            any(type(report.get(key)) is not bool for key in flags)):
        return ['missing reference audit schema']
    counts = ('reference_checked_edges', 'reference_density_samples', 'reference_adaptive_samples', 'reference_failed_edges')
    scalars = ('reference_coarse_max_step_rad', 'reference_fine_max_step_rad', 'reference_coarse_cost',
               'reference_fine_cost', 'reference_adaptive_cost', 'reference_ompl_path_length',
               'reference_max_coarse_fine_relative_error', 'reference_max_adaptive_fine_relative_error',
               'reference_audit_elapsed_s')
    if (any(type(report.get(key)) is not int or report[key] < 0 for key in counts) or
            any(type(report.get(key)) not in (int, float) or not math.isfinite(report[key]) or report[key] < 0 for key in scalars) or
            not isinstance(report.get('reference_reason'), str)):
        return ['invalid reference counts, scalars or reason']
    errors = []
    enabled, performed, passed = (report[key] for key in flags)
    if enabled is not expected_enabled:
        errors.append('reference audit mode differs from request')
    edges, grid, adaptive, failed = (report[key] for key in counts)
    if (failed > edges or grid + adaptive > 50000 or grid > 3001 * edges or adaptive > 227 * edges or
            grid < 3 * (edges - failed) or adaptive < 17 * (edges - failed)):
        errors.append('reference work counts violate bounded edge audit')
    if not enabled:
        if performed or passed or any(report[key] for key in (*counts, *scalars)) or report['reference_reason']:
            errors.append('disabled reference audit has activity')
        return errors
    if (report.get('objective_enabled') is not True or report.get('metric_cache_capacity') != 0 or
            report.get('single_copy_evaluation') is not False or
            report['reference_coarse_max_step_rad'] != .001 or report['reference_fine_max_step_rad'] != .0005):
        errors.append('reference mode or resolution differs from isolated audit')
    if not performed and (passed or any(report[key] for key in counts) or
                          any(report[key] for key in scalars[2:]) or report['reference_reason']):
        errors.append('unperformed reference audit claims observations')
    if passed and (not performed or failed or report.get('success') is not True or report['reference_reason'] or
                   report['reference_max_coarse_fine_relative_error'] > .0001 or
                   report['reference_max_adaptive_fine_relative_error'] > .001):
        errors.append('passed reference audit violates convergence, agreement or task outcome')
    if report.get('success') is True and (not performed or not passed):
        errors.append('successful requested reference audit is missing or failed')
    if passed and report.get('joint_path_length', 0) > 0 and (
            edges == 0 or report['reference_ompl_path_length'] <= 0 or
            any(report[key] < report['reference_ompl_path_length'] for key in
                ('reference_coarse_cost', 'reference_fine_cost', 'reference_adaptive_cost'))):
        errors.append('positive reference path lacks edges or lower-bounded finite cost')
    return errors


def profiling_errors(report):
    errors = []
    if type(report.get('profiling_schema_version')) is not int or report['profiling_schema_version'] != 1:
        errors.append('missing callback profiling schema')
    counters = ('search_cost_evaluations', 'search_metric_evaluations', 'search_metric_elapsed_ns',
                'conditioning_validity_calls', 'conditioning_validity_elapsed_ns', 'objective_elapsed_ns')
    for key in counters:
        value = report.get(key)
        if type(value) is not int or value < 0:
            errors.append(f'{key} is not a nonnegative integer')
    for key in ('solve_wall_time_s', 'audit_wall_time_s'):
        value = report.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            errors.append(f'{key} is missing, nonfinite or negative')
    if not errors:
        for calls, elapsed in (('search_cost_evaluations', 'objective_elapsed_ns'),
                               ('conditioning_validity_calls', 'conditioning_validity_elapsed_ns'),
                               ('search_metric_evaluations', 'search_metric_elapsed_ns')):
            if report[calls] == 0 and report[elapsed] != 0:
                errors.append(f'{elapsed} has time without completed callbacks')
        if report['search_metric_evaluations'] != report['search_cost_evaluations'] + report['conditioning_validity_calls']:
            errors.append('search metric counters do not cover conditioning callbacks')
        if report['objective_enabled'] is False and (report['search_cost_evaluations'] or report['objective_elapsed_ns']):
            errors.append('disabled objective has objective profiling activity')
    return errors


def report_errors(reports, *, enabled, hard, require_profile=False):
    errors = []
    if not reports:
        return ['missing typed planner report']
    for report in reports:
        if require_profile:
            errors.extend(profiling_errors(report))
        if report['objective_enabled'] != enabled or report['hard_constraints'] != hard:
            errors.append('effective conditioning mode differs from requested mode')
        if report['success'] and report['checked_samples'] == 0:
            errors.append('successful report has no audited samples')
        available = report.get('solution_available')
        approximate = report.get('approximate_solution')
        difference = report.get('solution_difference')
        if type(available) is not bool or type(approximate) is not bool:
            errors.append('solution type evidence is missing')
        elif available:
            if type(difference) not in (float, int) or not math.isfinite(difference) or difference < 0:
                errors.append('available solution has invalid goal difference')
        elif difference != -1 or approximate:
            errors.append('unavailable solution must have difference -1 and no approximate flag')
        if report['success'] and (available is not True or approximate is not False):
            errors.append('successful report is not an exact OMPL solution')
        if report['success'] and enabled and report.get('search_cost_evaluations', 0) == 0:
            errors.append('enabled objective was not evaluated during search')
        for key in ('min_sigma', 'max_condition', 'min_joint_margin', 'max_joint_step',
                    'joint_path_length', 'integrated_cost'):
            value = report.get(key)
            if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
                errors.append(f'{key} is missing, nonfinite or negative')
        if report['checked_samples'] > 50000:
            errors.append('audit exceeded its bounded sample count')
    return errors


def task_metric_errors(result, stage_count):
    errors = []
    if result.get('conditioning_metrics_valid') is not True:
        errors.append('common trajectory measurements are unavailable')
    for key in ('conditioning_min_sigma_m_per_rad', 'conditioning_max_condition',
                'conditioning_min_joint_margin', 'conditioning_joint_path_length_l2_rad',
                'conditioning_integrated_cost', 'conditioning_max_joint_step_rad',
                'integrated_squared_acceleration_rad2_s3', 'planned_execution_duration_s'):
        value = result.get(key)
        if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
            errors.append(f'{key} is missing, nonfinite or negative')
    times = result.get('planner_interface_wall_time_s', [])
    statuses = result.get('planner_interface_call_success', [])
    if not isinstance(times, list) or not isinstance(statuses, list):
        errors.append('planner interface timings/outcomes are not lists')
        return errors
    if len(times) < stage_count or len(times) != len(statuses):
        errors.append('planner interface timings do not cover the task')
    elif any(type(t) not in (float, int) or not math.isfinite(t) or t < 0 for t in times):
        errors.append('invalid planner interface timing')
    if any(type(status) is not bool for status in statuses):
        errors.append('invalid planner interface outcome')
    if sum(status is True for status in statuses) < stage_count:
        errors.append('successful interface calls do not cover the task')
    return errors


def lifecycle_errors(log, result):
    errors = []
    for marker in ('process has died', 'Traceback', 'Segmentation fault', 'Caught exception'):
        matching = [line for line in log.splitlines() if marker in line]
        if marker == 'process has died' and result.get('final_state') == 'FAILED':
            # The task executable deliberately returns 1 for a reported planning failure.
            matching = [line for line in matching if not re.search(
                r'\[mtc_plan_smoke-\d+\]: process has died \[pid \d+, exit code 1,', line)]
        if matching:
            errors.append(f'native lifecycle error: {marker}')
    return errors


def process_identity(pid):
    """Linux start ticks bind cleanup to the original isolated launch process."""
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return fields[19]
    except (OSError, IndexError):
        return None


def stop_recorded_launch(directory):
    """Clean up only a verified launch owner left by a stopped capture worker."""
    record = directory / 'launch_owner.json'
    if not record.exists():
        return
    owner = json.loads(record.read_text())
    pid = owner['pid']
    if type(pid) is not int or pid <= 1:
        raise RuntimeError('invalid recorded launch process owner')
    if owner.get('exited') or owner.get('start_ticks') is None or process_identity(pid) != owner['start_ticks']:
        return
    try:
        if os.getpgid(pid) != pid:
            raise RuntimeError('recorded launch is not an isolated process-group owner')
        for sig, grace in ((signal.SIGINT, 10), (signal.SIGKILL, 2)):
            os.killpg(pid, sig)
            deadline = time.monotonic() + grace
            while time.monotonic() < deadline:
                try:
                    os.killpg(pid, 0)
                except ProcessLookupError:
                    return
                time.sleep(0.1)
    except ProcessLookupError:
        return
    raise RuntimeError('recorded launch process group did not stop')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--timeout-s', type=float, default=45.0)
    parser.add_argument('--mode', choices=['upstream', 'control', 'objective', 'reject'], required=True)
    parser.add_argument('--planner-id', default='RRTstarkConfigDefault')
    parser.add_argument('--task-profile', choices=['single_goal', 'multistage'], default='single_goal')
    parser.add_argument('--scene-profile', choices=['none', 'barrier'], default='none')
    parser.add_argument('--joint-fixture', choices=list(JOINT_FIXTURES), default='baseline')
    parser.add_argument('--planning-budget-s', type=float)
    parser.add_argument('--planner-range', type=float, default=0.0)
    parser.add_argument('--planner-log-level', choices=['info', 'debug'], default='info')
    parser.add_argument('--planner-goal-bias', type=float, default=-1.0)
    parser.add_argument('--planner-objective', choices=['default', 'path_length'], default='default')
    parser.add_argument('--metric-cache-capacity', type=int, default=0)
    parser.add_argument('--single-copy-evaluation', action='store_true')
    parser.add_argument('--adaptive-cost-integration', action='store_true')
    parser.add_argument('--reference-audit', action='store_true')
    args = parser.parse_args()
    if not 0 <= args.metric_cache_capacity <= 32768 or (args.mode == 'upstream' and args.metric_cache_capacity != 0):
        parser.error('cache capacity must be in [0,32768] and upstream mode requires zero')
    if args.single_copy_evaluation and (args.mode == 'upstream' or args.metric_cache_capacity != 0):
        parser.error('single-copy diagnosis requires conditioned mode and no metric cache')
    if args.adaptive_cost_integration and (args.mode != 'objective' or args.single_copy_evaluation or args.metric_cache_capacity != 0):
        parser.error('adaptive cost requires objective mode and other optimizations disabled')
    if args.reference_audit and (args.mode != 'objective' or args.single_copy_evaluation or args.metric_cache_capacity != 0):
        parser.error('reference audit requires objective mode and other optimizations disabled')
    if not 1 <= args.seed <= 2**32 - 1 or not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error('seed must be a positive uint32 and timeout must be positive')
    if args.scene_profile == 'barrier' and args.task_profile != 'multistage':
        parser.error('barrier requires multistage')
    if args.planning_budget_s is not None and (not math.isfinite(args.planning_budget_s) or args.planning_budget_s <= 0):
        parser.error('planning budget must be finite and positive')
    if not math.isfinite(args.planner_range) or args.planner_range < 0:
        parser.error('planner range must be finite and nonnegative')
    if not math.isfinite(args.planner_goal_bias) or (args.planner_goal_bias != -1 and not 0 <= args.planner_goal_bias <= 1):
        parser.error('planner goal bias must be -1 (preserve original) or in [0,1]')
    args.output.mkdir(parents=True, exist_ok=False)
    fixture = joint_fixture(args.joint_fixture)
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from rosidl_runtime_py.convert import message_to_ordereddict
    from panda_manipulation_cpp.msg import ConditionedPlanReport
    from ament_index_python.packages import get_package_prefix
    import inspect

    environment = os.environ.copy()
    environment['ROS_DOMAIN_ID'] = str(30 + os.getpid() % 180)
    os.environ['ROS_DOMAIN_ID'] = environment['ROS_DOMAIN_ID']
    enabled = args.mode in ('objective', 'reject')
    hard = args.mode == 'reject'
    command = [
        'ros2', 'launch', 'panda_manipulation', 'mtc_plan_smoke.launch.py',
        f'planner_id:={args.planner_id}', f'ompl_seed:={args.seed}',
        f'conditioned_ompl:={str(args.mode != "upstream").lower()}',
        f'conditioning_objective:={str(enabled).lower()}',
        f'conditioning_hard_constraints:={str(hard).lower()}',
        f'conditioning_min_joint_margin:={0.5 if hard else 0.02}',
        f'conditioning_cache_capacity:={args.metric_cache_capacity}',
        f'conditioning_single_copy:={str(args.single_copy_evaluation).lower()}',
        f'conditioning_adaptive_cost:={str(args.adaptive_cost_integration).lower()}',
        f'conditioning_reference_audit:={str(args.reference_audit).lower()}',
        f'task_profile:={args.task_profile}', f'scene_profile:={args.scene_profile}',
        f'joint_fixture:={args.joint_fixture}',
        f'planner_range:={args.planner_range}',
        f'planner_log_level:={args.planner_log_level}',
        f'planner_goal_bias:={args.planner_goal_bias}',
        f'planner_objective:={args.planner_objective}',
        f'model_evidence_file:={args.output.resolve() / "model_inputs.json"}',
        'hold_after_result_s:=1.0',
    ]
    if args.planner_id in ('InformedRRTstarkConfigDefault', 'BITstarkConfigDefault'):
        if args.mode != 'upstream' or args.planner_objective != 'path_length':
            parser.error('optimizer references require native path-length planning')
        extra = ROOT / 'scripts/diagnostics/optimizer_reference/reference.launch.py'
        command[2:4] = [str(extra)]
    stage_count = 3 if args.task_profile == 'multistage' else 1
    if args.planning_budget_s is not None:
        command.extend([f'planner_timeout_s:={args.planning_budget_s}',
                        f'task_timeout_s:={args.planning_budget_s * stage_count + 5.0}'])
    manifest = {
        'schema': 1, 'scope': 'planning-only joint-space development smoke; not formal ablation',
        'mode': args.mode, 'seed': args.seed, 'command': command,
        'joint_fixture': args.joint_fixture, 'joint_positions': fixture,
        'source_commit': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        'dirty_source': bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT, text=True)),
        'source_sha256': {
            name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            for name in sorted(set(SOURCES) | {path.as_posix() for path in SOURCE_FILES})
        },
        'runtime_package_versions': runtime_package_versions((*RUNTIME_PACKAGES, 'moveit_planners_ompl', 'ompl')),
    }
    prefix = Path(get_package_prefix('panda_manipulation_cpp'))
    installed_inputs = {
        'mtc_plan_smoke': prefix / 'lib/panda_manipulation_cpp/mtc_plan_smoke',
        'conditioned_ompl_planner': prefix / 'lib/libconditioned_ompl_planner.so',
        'report_python_interface': Path(inspect.getfile(ConditionedPlanReport)),
    }
    manifest['installed_sha256'] = {
        name: hashlib.sha256(path.read_bytes()).hexdigest()
        for name, path in installed_inputs.items()
    }
    (args.output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    reports = []
    rclpy.init()
    node = rclpy.create_node('conditioned_smoke_capture')
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    subscription = node.create_subscription(
        ConditionedPlanReport, '/conditioned_ompl_report',
        lambda msg: reports.append(dict(message_to_ordereddict(msg))), qos,
    )
    process = None
    owner = None
    timed_out = False
    try:
        with (args.output / 'launch.log').open('w') as log:
            process = subprocess.Popen(command, cwd=ROOT, env=environment,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            owner = {'pid': process.pid, 'start_ticks': process_identity(process.pid), 'exited': False}
            (args.output / 'launch_owner.json').write_text(json.dumps(owner) + '\n')
            deadline = time.monotonic() + args.timeout_s
            while process.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            if process.poll() is None:
                timed_out = True
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        if owner is not None:
            owner['exited'] = process.poll() is not None
            (args.output / 'launch_owner.json').write_text(json.dumps(owner) + '\n')
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
    log = (args.output / 'launch.log').read_text()
    errors = []
    try:
        result = extract_result(log)
    except ValueError as error:
        result = {}
        errors.append(str(error))
    if args.mode == 'reject':
        if result.get('final_state') != 'FAILED' or not reports or any(r['success'] for r in reports):
            errors.append('hard-constraint negative control did not reject planning')
        if not any(r['rejected_states'] > 0 for r in reports):
            errors.append('negative control did not record state rejection')
    else:
        errors.extend(result_errors(result, args.task_profile, args.scene_profile))
        errors.extend(task_metric_errors(result, stage_count))
    errors.extend(fixture_result_errors(result, fixture))
    if not (args.output / 'model_inputs.json').is_file():
        errors.append('effective model inputs are missing')
    if args.mode != 'upstream':
        errors.extend(report_errors(reports, enabled=enabled, hard=hard, require_profile=True))
        for report in reports:
            errors.extend(cache_errors(report, args.metric_cache_capacity))
            errors.extend(single_copy_errors(report, args.single_copy_evaluation))
            errors.extend(integration_errors(report, args.adaptive_cost_integration))
            errors.extend(reference_errors(report, args.reference_audit))
    if timed_out or process.returncode != 0:
        errors.append(f'launch timeout={timed_out}, exit={process.returncode}')
    errors.extend(lifecycle_errors(log, result))
    output = {'passed': not errors, 'errors': errors, 'reports': reports, 'task_result': result,
              'model_inputs': json.loads((args.output / 'model_inputs.json').read_text())
              if (args.output / 'model_inputs.json').is_file() else None}
    (args.output / 'result.json').write_text(json.dumps(output, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'passed': not errors, 'mode': args.mode, 'reports': len(reports), 'errors': errors}))
    return 0 if not errors else 1


if __name__ == '__main__':
    raise SystemExit(main())

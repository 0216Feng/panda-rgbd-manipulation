"""Offline graph/hand diagnostic gates, not physical or SDK-cause evidence."""
from collections import Counter
from copy import deepcopy
import importlib.util
import json
import os
from pathlib import Path
import pytest
from panda_manipulation.gazebo_gripper_smoke_test import endpoint_errors, terminal_errors, EXERCISE_POLICY, FINGER_JOINTS
from panda_manipulation.sdk_interaction_probe import Interaction, SPEC, FULL_SERVICES, exercise_errors

ROOT = Path(__file__).resolve().parents[3]


def report():
    phases = []
    for index, (name, target, start) in enumerate((('close', .015, [.04, .04]), ('open', .04, [.015, .015])), 1):
        phases.append(dict(phase=name, target_m=target, accepted=True, goal_uuid=[index] * 16,
            action_status=4, error_code=0, sent_monotonic_s=index * 5., accepted_monotonic_s=index * 5. + .01,
            terminal_monotonic_s=index * 5. + 2., endpoint_verified_monotonic_s=index * 5. + 2.1,
            endpoint_positions_m=[target, target], receipt_age_s=.01, header_age_s=.02,
            joint_names=FINGER_JOINTS[:], start_positions_m=start,
            trajectory_points=[dict(positions_m=start, time_from_start_s=.1),
                               dict(positions_m=[target, target], time_from_start_s=1.5)]))
    return dict(policy=EXERCISE_POLICY, final_state='SUCCESS', controller='panda_hand_controller',
                linger_after_result=True, feedback_clock_scope='simulation_and_receipt', phases=phases)


@pytest.mark.parametrize('fault', ['canceled_zero', 'code', 'uuid', 'reused_uuid', 'target', 'waveform', 'endpoint',
                                 'stale', 'no_header', 'clock', 'linger', 'overlap', 'nonfinite', 'incomplete'])
def test_success_labels_do_not_hide_missing_or_wrong_actual_goal_evidence(fault):
    value = report(); phase = value['phases'][0]
    if fault == 'canceled_zero':phase['action_status'] = 5
    elif fault == 'code':phase['error_code'] = -5
    elif fault == 'uuid':phase['goal_uuid'] = []
    elif fault == 'reused_uuid':value['phases'][1]['goal_uuid'] = phase['goal_uuid']
    elif fault == 'target':phase['target_m'] = .02
    elif fault == 'waveform':phase['trajectory_points'][1]['time_from_start_s'] = 1.
    elif fault == 'endpoint':phase['endpoint_positions_m'] = [.04, .04]
    elif fault == 'stale':phase['receipt_age_s'] = .51
    elif fault == 'no_header':phase['header_age_s'] = None
    elif fault == 'clock':value['feedback_clock_scope'] = 'receipt_only'
    elif fault == 'linger':value['linger_after_result'] = False
    elif fault == 'overlap':value['phases'][1]['sent_monotonic_s'] = 1.
    elif fault == 'nonfinite':phase['terminal_monotonic_s'] = float('nan')
    else:value['phases'].pop()
    assert exercise_errors(value)


@pytest.mark.parametrize('graph', ['control_only', 'extended_moveit'])
@pytest.mark.parametrize('exercise', ['idle', 'hand'])
def test_four_cells_require_warmup_registered_graph_and_finished_exercise(graph, exercise):
    observation = Interaction(graph, exercise)
    assert not observation.ready(29.99)
    observation.observe_services([(name, ['fixture/Service']) for name in FULL_SERVICES])
    if exercise == 'hand':
        assert not observation.ready(30.)
        observation.observe_hand(report())
    assert observation.ready(30.) and not observation.errors
    result = observation.report()
    assert result['observer_sends_actions'] is result['object_pick_or_arm_motion_claimed'] is False
    assert result['child_hand_actions_expected'] == (2 if exercise == 'hand' else 0)


def test_failed_or_contradictory_exercise_stays_failed_and_idle_disallows_actions():
    observation = Interaction('extended_moveit', 'hand')
    value = report(); observation.observe_hand(value)
    changed = deepcopy(value); changed['final_state'] = 'FAILED'; observation.observe_hand(changed)
    assert not observation.ready(100.) and observation.errors
    idle = Interaction('control_only', 'idle'); idle.observe_hand(value)
    assert idle.errors and not idle.ready(100.)
    with pytest.raises(ValueError):Interaction('other', 'hand')


@pytest.mark.parametrize('positions,target,receipt,header', [([.04, .04], .015, .01, .01),
    ([float('nan'), .04], .04, .01, .01), ([.04, .04], .04, .6, .01),
    ([.04, .04], .04, .01, -.01), ([.04, .04], .04, .01, 'bad')])
def test_smoke_endpoint_scope_is_finite_fresh_and_actually_reaches_target(positions, target, receipt, header):
    assert endpoint_errors(positions, target, receipt, header)


def test_valid_endpoint_and_protocol_match_actual_declared_eight_case_design():
    from panda_manipulation.sdk_exit_probe import SPEC as ACTIVITY_SPEC
    assert ACTIVITY_SPEC['readiness_timeout_s'] == SPEC['readiness_timeout_s']
    assert ACTIVITY_SPEC['dwell_s'] == SPEC['dwell_s']
    assert not terminal_errors(4, 0)
    assert not endpoint_errors([.015, .015], .015, .01, .02)
    assert not exercise_errors(report())
    protocol = json.loads((ROOT / 'docs/protocols/sdk_exit_interactions_v1.json').read_text())
    assert protocol['warmup_floor_s'] == SPEC['warmup_floor_s'] == 30.
    assert protocol['readiness_timeout_s'] == SPEC['readiness_timeout_s'] == 60.
    assert protocol['dwell_s'] == SPEC['dwell_s'] == 20.
    assert set(protocol['required_extended_services']) == FULL_SERVICES
    assert len(protocol['cases']) == len({case['case_id'] for case in protocol['cases']}) == 8
    assert set(Counter((case['graph'], case['exercise']) for case in protocol['cases']).values()) == {2}
    assert protocol['cases'][:4] == list(reversed([dict(case, case_id=case['case_id'].replace('_02', '_01')) for case in protocol['cases'][4:]]))
    assert protocol['root_cause_claimed'] is protocol['pick_or_release_acceptance_claimed'] is False


@pytest.mark.parametrize('graph', ['control_only', 'extended_moveit'])
def test_launch_factors_disable_arm_smoke_and_retain_only_explicit_hand_exercise(graph):
    from launch import LaunchContext
    from launch.actions import IncludeLaunchDescription
    path = ROOT / 'src/panda_manipulation/launch/sdk_interaction_probe.launch.py'
    spec = importlib.util.spec_from_file_location('_sdk_interaction_launch', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    context = LaunchContext(); context.launch_configurations.update(graph=graph, exercise='hand', world='/tmp/world.sdf')
    includes = [action for action in module.generate_launch_description().entities if isinstance(action, IncludeLaunchDescription)]
    assert sum(action.condition.evaluate(context) for action in includes) == 1
    source = path.read_text()
    assert "'run_smoke_test': 'false'" in source and "'move_to_ready': 'false'" in source
    assert "'linger_after_result': True" in source and 'pick_plan_pipeline' not in source


@pytest.mark.parametrize('status,code', [(5, 0), (6, 0), (4, -5), (True, 0), (4, False)])
def test_smoke_action_status_and_error_types_are_strict(status, code):
    assert terminal_errors(status, code)


def test_legacy_linger_default_is_off_and_shutdown_is_idempotent():
    source = (ROOT / 'src/panda_manipulation/panda_manipulation/gazebo_gripper_smoke_test.py').read_text()
    assert "declare_parameter('linger_after_result', False)" in source
    assert 'rclpy.try_shutdown()' in source and 'ExternalShutdownException' in source


@pytest.mark.parametrize('fault', ['none', 'parent', 'dead', 'command'])
def test_retained_client_child_requires_real_live_owned_interpreter_and_entrypoint(tmp_path, fault):
    import sys
    sys.path.insert(0, str(ROOT / 'scripts'))
    import run_sdk_exit_probe as probe
    base = tmp_path / 'proc/123'; base.mkdir(parents=True)
    fields = ['Z' if fault == 'dead' else 'S', '999' if fault == 'parent' else '222', '222'] + ['0'] * 19
    fields[19] = '100'; (base / 'stat').write_text('123 (python3) ' + ' '.join(fields))
    (base / 'exe').symlink_to(sys.executable)
    script = str(ROOT / 'install/panda_manipulation/lib/panda_manipulation/gazebo_gripper_smoke_test')
    (base / 'cmdline').write_bytes(os.fsencode(sys.executable) + b'\0' + os.fsencode('foreign' if fault == 'command' else script) + b'\0')
    log = tmp_path / 'log'; log.write_text('[INFO] [gazebo_gripper_smoke_test-11]: process started with pid [123]\n')
    if fault == 'none':
        result = probe.retained_hand_process(log, 222, proc_root=tmp_path / 'proc')
        assert result['alive_before_sdk_stop'] and result['read_only'] and not result['python_heap_inspected']
    else:
        with pytest.raises(ValueError):probe.retained_hand_process(log, 222, proc_root=tmp_path / 'proc')

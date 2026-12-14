"""Bounded worker and two independent guard checks for a projected transfer."""
from concurrent.futures import Future
import json
from copy import deepcopy
from math import isfinite, hypot
import re
import subprocess
import sys
import threading
import time

from .carry_time_law import ARM, geometry_digest, time_ns, trajectory_inputs
from .command_clearance import metric_errors
from .shared_arm_timing import trajectory_digest
from .transfer_spline_guard import POLICY as GUARD, request_for, response_evidence

POLICY = 'flat_loaded_transfer_projected_spline_v1'
MAX_WALL_S = 6.
MAX_BYTES = 2_000_000
STRETCH_PROFILES_MILLI = (1025, 1035, 1045)
SEARCH_MARKER = 'SPLINE_PROJECTION_SEARCH '
ANCHOR_WAIT_S = .15
ANCHOR_POLL_S = .005
CALIBRATED_REST = 'bounded_calibrated_projection_rest_v1'
MAX_REST_GEOMETRY_BOUND_RAD = 2e-6


def calibrated_rest_proof(velocities, first_interval_ns):
    if (type(first_interval_ns) is not int or first_interval_ns<=0 or len(velocities)!=len(ARM)
            or any(type(v) not in (int,float) or not isfinite(v) for v in velocities)):
        raise ValueError('invalid calibrated projection reference derivative')
    # The two affected quintic Bezier controls are dt*v/5 and 2*dt*v/5.
    bound=.4*(first_interval_ns*1e-9)*hypot(*velocities)
    if not isfinite(bound) or bound>MAX_REST_GEOMETRY_BOUND_RAD:
        raise ValueError('calibrated projection reference rest correction exceeds 2 microradians')
    return dict(policy=CALIBRATED_REST,reference_velocities=list(velocities),first_interval_ns=first_interval_ns,
                geometry_bound_rad=bound)


def calibrated_rest_seed(reference):
    path,times=trajectory_inputs(reference,check_initial_velocity=False)
    proof=calibrated_rest_proof(list(path.points[0].velocities),times[1])
    seed=deepcopy(reference)
    seed.joint_trajectory.points[0].velocities=[0.]*len(ARM)
    return seed,proof


def validate_search(search, reference_ns, duration_ns):
    if set(search) != {'stretch_milli', 'attempts'} or type(reference_ns) is not int or reference_ns <= 0:
        raise ValueError('transfer spline search scope differs')
    attempts = search['attempts']
    if not isinstance(attempts, list) or not 1 <= len(attempts) <= len(STRETCH_PROFILES_MILLI):
        raise ValueError('transfer spline search exceeds its profile bound')
    for index, attempt in enumerate(attempts):
        if (set(attempt) != {'stretch_milli', 'infeasible_joint'} or type(attempt['stretch_milli']) is not int
                or attempt['stretch_milli'] != STRETCH_PROFILES_MILLI[index]
                or (attempt['infeasible_joint'] not in ARM if index + 1 < len(attempts)
                    else attempt['infeasible_joint'] is not None)):
            raise ValueError('transfer spline search did not select the first feasible profile')
    selected = search['stretch_milli']
    if type(selected) is not int or selected != attempts[-1]['stretch_milli']:
        raise ValueError('transfer spline selected stretch differs')
    # The fixed 5% ramp from 70% to 90% adds 1% of the stretched reference horizon.
    stretched_ns = round(reference_ns * (selected / 1000.))
    if type(duration_ns) is not int or abs(duration_ns - stretched_ns - round(stretched_ns * .01)) > 1:
        raise ValueError('transfer spline search duration differs from the selected profile')


def project_async(node, reference, accepted, failed, *, calibrated_rest=False):
    """Count worker time against the original task budget without blocking feedback."""
    from moveit_msgs.msg import RobotTrajectory
    from rclpy.clock import Clock, ClockType
    from rclpy.serialization import deserialize_message, serialize_message
    from .computation_budget import BudgetExceeded

    try:
        remaining = node.computation_budget.admit('flat_transfer_spline_projection')
        allowance = min(MAX_WALL_S, remaining)
        payload = serialize_message(reference)
        if not payload or len(payload) > MAX_BYTES or allowance <= 0.:
            raise ValueError('transfer spline projection input or budget outside bound')
        rest=calibrated_rest_seed(reference)[1] if calibrated_rest else None
    except (BudgetExceeded, ValueError, TypeError, AttributeError) as error:
        failed(str(error))
        return
    result = Future()
    began = time.monotonic()

    def work():
        try:
            argv=[sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker']
            if calibrated_rest:argv.append('--calibrated-rest')
            outcome = subprocess.run(argv,
                input=payload, capture_output=True, timeout=allowance, check=False)
            if outcome.returncode or not outcome.stdout or len(outcome.stdout) > MAX_BYTES:
                reason = outcome.stderr.decode(errors='replace').strip().splitlines()[-1:]
                raise ValueError('transfer spline worker refused: ' + (reason[0] if reason else str(outcome.returncode)))
            reports = [line[len(SEARCH_MARKER):] for line in outcome.stderr.decode(errors='replace').splitlines()
                       if line.startswith(SEARCH_MARKER)]
            if len(reports) != 1 or len(reports[0]) > 4096:
                raise ValueError('transfer spline worker search evidence missing')
            result.set_result((outcome.stdout, json.loads(reports[0])))
        except (subprocess.TimeoutExpired, OSError, ValueError) as error:
            result.set_exception(error)

    def poll():
        if not node.active:
            stop()
            return
        if not result.done() and time.monotonic() - began < allowance:
            return
        stop()
        try:
            node.computation_budget.check()
            if not result.done() or time.monotonic() - began > allowance:
                raise ValueError('transfer spline projection wall deadline exceeded')
            projected_bytes, search = result.result()
            candidate = deserialize_message(projected_bytes, RobotTrajectory)
            if geometry_digest(candidate) != geometry_digest(reference):
                raise ValueError('transfer spline projection changed the joint knots')
            reference_ns = time_ns(reference.joint_trajectory.points[-1])
            duration_ns = time_ns(candidate.joint_trajectory.points[-1])
            validate_search(search, reference_ns, duration_ns)
            record = dict(policy=POLICY, source_sha256=trajectory_digest(reference),
                          command_sha256=trajectory_digest(candidate), geometry_sha256=geometry_digest(candidate),
                          duration_ns=duration_ns, source_duration_ns=reference_ns, search=search)
            if rest is not None:
                if any(candidate.joint_trajectory.points[0].velocities):
                    raise ValueError('calibrated projection did not preserve exact rest')
                record['calibrated_rest']=rest
        except (BudgetExceeded, ValueError, TypeError, AttributeError, IndexError, KeyError, RuntimeError,
                subprocess.TimeoutExpired, OSError) as error:
            failed(str(error))
            return
        accepted(candidate, record)

    def stop():
        timer.cancel()
        node.destroy_timer(timer)

    threading.Thread(target=work, name='transfer-spline-projection', daemon=True).start()
    timer = node.create_timer(.005, poll, clock=Clock(clock_type=ClockType.STEADY_TIME))


def verify_async(node, trajectory, constraints, scope, accepted, failed):
    from .computation_budget import BudgetExceeded

    try:
        node.computation_budget.check()
        request = request_for(trajectory, constraints)
    except (BudgetExceeded, ValueError, TypeError, AttributeError) as error:
        failed(str(error))
        return

    def received(response):
        if not node.active:
            return
        try:
            node.computation_budget.check()
            evidence = response_evidence(request, response, scope)
        except (BudgetExceeded, ValueError, TypeError, AttributeError, KeyError, IndexError) as error:
            failed(str(error))
            return
        accepted(evidence)

    node.call_place_precheck_service(node.transfer_spline_guard_client, request, received, failed,
                                     timeout_s=7., remove_pending_on_failure=True)


def await_guarded_anchor(node, anchor, record, accepted, failed):
    """Wait for queued feedback after an audit; never wait through measured drift."""
    from rclpy.clock import Clock, ClockType
    from .attachment_calibration import CalibrationReferenceStale
    from .computation_budget import BudgetExceeded
    from .private_loaded_reverse import LoadedFeedbackStale, verify_anchor
    from .shared_hand_execution import FeedbackAdmissionError
    from .shared_hold_clock_alignment import waitable

    began = time.monotonic()
    timer = None
    record.update(started_monotonic_s=began, maximum_wait_s=ANCHOR_WAIT_S, attempts=[], outcome='PENDING')

    def stop(outcome, reason=None):
        nonlocal timer
        if timer is not None:
            timer.cancel()
            node.destroy_timer(timer)
            timer = None
        record.update(outcome=outcome, reason=reason, ended_monotonic_s=time.monotonic())

    def poll():
        nonlocal timer
        if not node.active:
            stop('ABANDONED', 'task became inactive')
            return
        now = time.monotonic()
        if now - began > ANCHOR_WAIT_S or len(record['attempts']) >= 32:
            reason = 'projected transfer anchor wait exceeded 150 ms'
            stop('REJECTED', reason)
            failed(reason)
            return
        wait = None
        try:
            node.computation_budget.check()
            verify_anchor(node, anchor)
        except LoadedFeedbackStale:
            wait = 'stale_joint_feedback'
        except CalibrationReferenceStale:
            wait = 'stale_payload_feedback'
        except FeedbackAdmissionError as error:
            if waitable(error.evidence):
                wait = 'joint_header_clock'
            else:
                stop('REJECTED', str(error))
                failed(str(error))
                return
        except (BudgetExceeded, ValueError, KeyError, TypeError, AttributeError, IndexError) as error:
            stop('REJECTED', str(error))
            failed(str(error))
            return
        record['attempts'].append(dict(monotonic_s=now, wait=wait))
        if wait is None:
            if time.monotonic() - began > ANCHOR_WAIT_S:
                reason = 'projected transfer anchor wait exceeded 150 ms'
                stop('REJECTED', reason)
                failed(reason)
                return
            stop('ACCEPTED')
            accepted()
        elif timer is None:
            timer = node.create_timer(ANCHOR_POLL_S, poll, clock=Clock(clock_type=ClockType.STEADY_TIME))

    poll()


def validate_anchor_wait(record):
    start, end = record['started_monotonic_s'], record['ended_monotonic_s']
    attempts = record['attempts']
    if (record['outcome'] != 'ACCEPTED' or record['reason'] is not None or record['maximum_wait_s'] != ANCHOR_WAIT_S
            or not 0. <= end - start <= ANCHOR_WAIT_S or not 1 <= len(attempts) <= 32
            or attempts[-1]['wait'] is not None
            or any(row['wait'] not in ('stale_joint_feedback', 'stale_payload_feedback', 'joint_header_clock')
                   for row in attempts[:-1])):
        raise ValueError('projected transfer lacks a bounded fresh-anchor admission')
    stamps = [row['monotonic_s'] for row in attempts]
    if not start <= stamps[0] <= stamps[-1] <= end or any(a > b for a, b in zip(stamps, stamps[1:])):
        raise ValueError('projected transfer anchor wait clock differs')


def approved_command(cache, reference, selected):
    if cache is None or cache['projection'] != selected['spline_projection']:
        raise ValueError('projected transfer cache differs from the selected branch')
    projection = cache['projection']
    if trajectory_digest(reference) != projection['source_sha256']:
        raise ValueError('fresh retiming differs from the projected transfer reference')
    candidate = cache['trajectory']
    if trajectory_digest(candidate) != projection['command_sha256'] or geometry_digest(candidate) != projection['geometry_sha256']:
        raise ValueError('cached projected command changed')
    return candidate, projection


def validate_record(projection, guard, digest, duration_ns):
    from .loaded_transfer_duration import rejection_reasons
    if (projection['policy'] != POLICY or guard['policy'] != GUARD or guard['phase'] != 'ATTACHED_TRANSFER'
            or projection['command_sha256'] != digest or guard['command_sha256'] != digest
            or type(duration_ns) is not int or projection['duration_ns'] != duration_ns or guard['duration_ns'] != duration_ns
            or guard['retimed'] is not False or guard['sampled_scene_only'] is not True
            or not isfinite(guard['wall_time_s']) or not 0. <= guard['wall_time_s'] <= 6.15
            or any(not re.fullmatch('[0-9a-f]{64}', projection[key]) for key in
                   ('source_sha256', 'geometry_sha256', 'command_sha256'))):
        raise ValueError('projected spline record does not bind the exact command')
    clearance = guard['clearance']
    if 'search' in projection or 'source_duration_ns' in projection:
        validate_search(projection['search'], projection['source_duration_ns'], duration_ns)
    if (clearance['sampling_rule'] != 'transfer_spline_knots_and_midpoints_v1'
            or metric_errors(clearance, guard['validated_samples'])
            or rejection_reasons(duration_ns, clearance['minimum_world_clearance_m'])):
        raise ValueError('projected spline timing or sampled clearance failed')

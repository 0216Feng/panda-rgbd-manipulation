"""Read-only gating of graph discovery and a separately owned hand exercise."""
from copy import deepcopy
from math import isfinite
from .gazebo_gripper_smoke_test import EXERCISE_POLICY, FINGER_JOINTS, endpoint_errors, startup_readback_errors
from .hand_cancellation import uuid_values
from types import SimpleNamespace

POLICY = 'sdk_exit_interaction_probe_v1'
SPEC = dict(policy=POLICY, warmup_floor_s=30., readiness_timeout_s=60., dwell_s=20.,
            graph_options=['control_only', 'extended_moveit'], exercise_options=['idle', 'hand'],
            expected_hand_targets_m=[.015, .04], linger_after_result=True,
            action_waveform='existing gripper smoke: measured start .1 s, target 1.5 s; pause 1 s',
            object_pick_or_arm_trajectory_requested=False)
FULL_SERVICES = {'/plan_kinematic_path', '/get_planning_scene', '/evaluate_payload_prediction',
                 '/retime_arm_trajectory', '/evaluate_trajectory_clearance'}


def exercise_errors(report, *, require_startup_admission=False):
    try:
        if (report['policy'] != EXERCISE_POLICY or report['final_state'] != 'SUCCESS'
                or report['controller'] != 'panda_hand_controller' or report['linger_after_result'] is not True
                or report['feedback_clock_scope'] != 'simulation_and_receipt'):
            raise ValueError('exercise result/retained-client/clock scope differs')
        phases = report['phases']
        if [phase['phase'] for phase in phases] != ['close', 'open']:raise ValueError('exercise phases missing or repeated')
        uuids = []
        for phase, target in zip(phases, SPEC['expected_hand_targets_m']):
            uuids.append(uuid_values(SimpleNamespace(uuid=phase['goal_uuid'])))
            if (phase['accepted'] is not True or type(phase['action_status']) is not int or phase['action_status'] != 4
                    or type(phase['error_code']) is not int or phase['error_code'] != 0 or phase['target_m'] != target):
                raise ValueError('strict exercise action terminal differs')
            start = phase['start_positions_m']
            if (phase['joint_names'] != FINGER_JOINTS or len(start) != 2
                    or any(type(value) not in (int, float) or not isfinite(value) or not 0 <= value <= .040001 for value in start)
                    or phase['trajectory_points'] != [dict(positions_m=start, time_from_start_s=.1),
                                                     dict(positions_m=[target, target], time_from_start_s=1.5)]):
                raise ValueError('exercise actual trajectory differs')
            times = [phase[key] for key in ('sent_monotonic_s', 'accepted_monotonic_s', 'terminal_monotonic_s', 'endpoint_verified_monotonic_s')]
            if any(type(value) not in (int, float) or not isfinite(value) for value in times) or times != sorted(times):
                raise ValueError('exercise time ordering differs')
            if phase['header_age_s'] is None or endpoint_errors(phase['endpoint_positions_m'], target, phase['receipt_age_s'], phase['header_age_s']):
                raise ValueError('exercise endpoint or freshness differs')
        if uuids[0] == uuids[1]:raise ValueError('exercise UUID reused')
        if phases[1]['sent_monotonic_s'] <= phases[0]['endpoint_verified_monotonic_s']:
            raise ValueError('exercise overlapped or reordered')
        if require_startup_admission:
            admission = report['startup_admission']
            if (admission['startup_timeout_s'] != 30. or admission['controller_observation']['controller'] != 'panda_hand_controller'
                    or admission['controller_observation']['service_name'] != '/controller_manager/list_controllers'
                    or admission['joint_header_age_s'] is None or startup_readback_errors(admission, phases[0])):
                raise ValueError('original-deadline active controller startup admission missing or invalid')
        return []
    except (KeyError, ValueError, TypeError, AttributeError, IndexError) as error:return ['hand exercise: ' + str(error)]


class Interaction:
    def __init__(self, graph, exercise, *, require_startup_admission=False):
        if graph not in SPEC['graph_options'] or exercise not in SPEC['exercise_options']:raise ValueError('unknown interaction cell')
        self.graph = graph; self.exercise = exercise; self.services = {}; self.hand = None; self.errors = []
        self.require_startup_admission = require_startup_admission

    def observe_services(self, values):self.services = {name: list(types) for name, types in values if name in FULL_SERVICES}

    def observe_hand(self, report):
        if self.exercise != 'hand':
            self.errors.append('unexpected exercise in idle cell'); return
        if self.hand is not None and report != self.hand:self.errors.append('exercise terminal changed')
        self.hand = deepcopy(report)
        self.errors.extend(exercise_errors(report, require_startup_admission=self.require_startup_admission))

    def ready(self, elapsed):
        return (not self.errors and elapsed >= SPEC['warmup_floor_s']
                and (self.graph != 'extended_moveit' or FULL_SERVICES.issubset(self.services))
                and (self.exercise == 'idle' or self.hand is not None and not exercise_errors(self.hand, require_startup_admission=self.require_startup_admission)))

    def report(self):
        return dict(spec=deepcopy(SPEC), graph=self.graph, exercise=self.exercise, observed_services=deepcopy(self.services),
                    hand_exercise=deepcopy(self.hand), errors=self.errors[:], observer_sends_actions=False,
                    require_startup_admission=self.require_startup_admission,
                    child_hand_actions_expected=2 if self.exercise == 'hand' else 0,
                    object_pick_or_arm_motion_claimed=False, exact_full_task_graph_claimed=False)

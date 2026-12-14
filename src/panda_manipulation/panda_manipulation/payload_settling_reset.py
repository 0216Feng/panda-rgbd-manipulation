"""Opt-in v2 admission core with replayable finite-motion resets."""
from copy import deepcopy

from .execution_scene_readback import _pose
from .payload_settling import JOINTS, SPEC, SettlingWindow, number

POLICY = 'shared_payload_settling_reset_v2'
CONTRACT = dict(SPEC, policy=POLICY, finite_motion_resets_window=True,
                rejected_stable_history_retained=True, malformed_input_fails_closed=True)


def finite_held_feedback(value):
    if (value['joint_names'] != JOINTS or len(value['positions']) != 9
            or len(value['velocities']) != 9):
        raise ValueError('settling reset feedback is incomplete')
    for field in ('positions', 'velocities'):
        for item in value[field]:
            number(item)
    if (any(not 0. <= number(value[k]) <= .15 for k in ('header_age_s','receipt_age_s'))
            or any(abs(p-.024) > .004 for p in value['positions'][7:])):
        raise ValueError('settling reset feedback is stale or not holding')


class ResetSettlingWindow:
    def __init__(self, began):
        self.began = number(began)
        self.window = SettlingWindow(self.began)
        self.observations = []
        self.reset_count = 0
        self.active_start = None
        self.accepted = False
        self.failed = False
        self.failure_reason = ''

    def add(self, sample, feedback, observed_at):
        if self.accepted or self.failed:
            raise ValueError('settling reset window is terminal')
        try:
            return self._add(sample, feedback, observed_at)
        except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
            self.failed = True
            self.failure_reason = str(error)
            raise

    def _add(self, sample, feedback, observed_at):
        at = number(observed_at)
        if not 0. <= at-self.began <= SPEC['maximum_wait_s']:
            raise ValueError('settling reset observation outside deadline')
        if len(self.observations) >= SPEC['maximum_observations']:
            raise ValueError('settling reset observation capacity exceeded')
        if (type(sample['sequence']) is not int or sample['sequence'] <= 0
                or sample['pose']['frame_id'] != 'world'
                or not 0. <= at-number(sample['received_monotonic_s']) <= .15):
            raise ValueError('settling reset sample identity/freshness differs')
        _pose(sample['pose'])
        finite_held_feedback(feedback)
        if self.observations:
            previous = self.observations[-1]
            if (at < previous['observed_monotonic_s']
                    or sample['sequence'] < previous['sample']['sequence']
                    or sample['received_monotonic_s'] < previous['sample']['received_monotonic_s']
                    or sample['sequence'] == previous['sample']['sequence'] and sample != previous['sample']):
                raise ValueError('settling reset sample/time is reordered or relabelled')
        reason = ''
        if any(abs(v) > (.02 if i < 7 else .002) for i,v in enumerate(feedback['velocities'])):
            reason = 'finite_speed'
        elif self.window.observations and any(
                abs(a-b) > (.001 if i < 7 else .0001) for i,(a,b) in enumerate(zip(
                    self.window.observations[0]['feedback']['positions'],feedback['positions']))):
            reason = 'finite_position_drift'
        if reason:
            if self.window.observations:
                self.reset_count += 1
            self.window = SettlingWindow(self.began)
            self.active_start = None
        else:
            if self.active_start is None:
                self.active_start = len(self.observations)
            self.accepted = self.window.add(sample, feedback, at)
        self.observations.append(deepcopy(dict(sample=sample,feedback=feedback,
            observed_monotonic_s=at,ready=not reason,reset_reason=reason,
            segment=self.reset_count,accepted=self.accepted)))
        return self.accepted

    def snapshot(self):
        return dict(policy=POLICY,contract=deepcopy(CONTRACT),started_monotonic_s=self.began,
            completed_monotonic_s=self.observations[-1]['observed_monotonic_s'] if self.observations else self.began,
            observations=deepcopy(self.observations),reset_count=self.reset_count,
            active_start=self.active_start,accepted=self.accepted,failed=self.failed,
            failure_reason=self.failure_reason,action_commanded=False,computation_budget_excluded=False)

    def event(self):
        if not self.accepted or self.failed:
            raise ValueError('settling reset has not been admitted')
        return self.snapshot()


def event_errors(event):
    try:
        if (event['policy'] != POLICY or event['contract'] != CONTRACT or event['accepted'] is not True
                or event['failed'] is not False or event['failure_reason'] != ''
                or event['action_commanded'] is not False or event['computation_budget_excluded'] is not False
                or any(type(event['contract'].get(k)) is not type(v) for k,v in CONTRACT.items())):
            raise ValueError('settling reset event contract differs')
        window = ResetSettlingWindow(event['started_monotonic_s'])
        number(event['completed_monotonic_s'])
        if (type(event['reset_count']) is not int or event['active_start'] is not None
                and type(event['active_start']) is not int):
            raise ValueError('settling reset event index types differ')
        for row in event['observations']:
            if (type(row['ready']) is not bool or type(row['accepted']) is not bool
                    or type(row['segment']) is not int or not isinstance(row['reset_reason'],str)):
                raise ValueError('settling reset row types differ')
            window.add(row['sample'],row['feedback'],row['observed_monotonic_s'])
        if not window.accepted or window.snapshot() != event:
            raise ValueError('settling reset event does not replay')
        return []
    except (ValueError, KeyError, TypeError, AttributeError, IndexError, OverflowError) as error:
        return ['payload settling reset: ' + str(error)]

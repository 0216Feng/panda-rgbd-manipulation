"""Observe one owned goal cancellation; acknowledgement is not a physical stop."""
from time import monotonic
from numbers import Integral


POLICY = 'shared_hand_cancel_v1'
ACK_WAIT_S = 5.
TERMINAL_WAIT_S = 5.


def uuid_values(goal_id):
    values = list(goal_id.uuid)
    if len(values) != 16 or any(not isinstance(v, Integral) or isinstance(v, bool)
                               or not 0 <= v <= 255 for v in values):
        raise ValueError('invalid cancellation goal UUID')
    return [int(v) for v in values]


def cancellation_errors(report, policy=POLICY):
    if not isinstance(report, dict):
        return ['cancellation record missing']
    errors = []
    if (report.get('policy') != policy or report.get('requested') is not True
            or report.get('ack_wait_s') != ACK_WAIT_S or report.get('terminal_wait_s') != TERMINAL_WAIT_S):
        errors.append('cancellation scope differs')
    goal_id = report.get('goal_uuid')
    if (not isinstance(goal_id, list) or len(goal_id) != 16
            or any(type(v) is not int or not 0 <= v <= 255 for v in goal_id)):
        errors.append('cancellation goal UUID missing')
    if (type(report.get('ack_return_code')) is not int or report['ack_return_code'] != 0
            or report.get('ack_goal_uuids') != [goal_id] or report.get('acknowledged') is not True):
        errors.append('owned-goal cancellation acknowledgement missing')
    if report.get('terminal_status') != 5 or type(report.get('terminal_status')) is not int:
        errors.append('owned goal did not reach canceled terminal status')
    for key, limit in (('ack_elapsed_s', ACK_WAIT_S), ('terminal_elapsed_s', TERMINAL_WAIT_S)):
        elapsed = report.get(key)
        if type(elapsed) not in (int, float) or not 0 <= elapsed <= limit:
            errors.append(key + ' missing or outside budget')
    if report.get('transport_errors'):
        errors.append('cancellation transport or deadline error')
    return errors


class CancellationObservation:
    def __init__(self, node, handle, result_future, stage, reason, done, steady_clock, now=monotonic,
                 policy=POLICY, error_code_reader=lambda result: result.error_code):
        self.node, self.handle, self.result_future = node, handle, result_future
        self.done, self.clock, self.now = done, steady_clock, now
        self.policy, self.error_code_reader = policy, error_code_reader
        self.started_at = now()
        self.ack_at, self.terminal_at, self.finished, self.timer = None, None, False, None
        self.record = dict(policy=policy, stage=stage, original_reason=reason, requested=True,
                           goal_uuid=[], ack_wait_s=ACK_WAIT_S, terminal_wait_s=TERMINAL_WAIT_S,
                           ack_return_code=None, ack_goal_uuids=[], acknowledged=False,
                           terminal_status=None, terminal_error_code=None, ack_elapsed_s=None,
                           terminal_elapsed_s=None, transport_errors=[], verified=False,
                           physical_stop_verified=False)
        try:
            self.record['goal_uuid'] = uuid_values(handle.goal_id)
        except (ValueError, TypeError, AttributeError) as error:
            self.record['transport_errors'].append(str(error))

    def start(self):
        try:
            self.timer = self.node.create_timer(.02, self.tick, clock=self.clock)
        except Exception as error:
            self.record['transport_errors'].append('cancel observer timer: ' + str(error))
        try:
            cancel_future = self.handle.cancel_goal_async()
            cancel_future.add_done_callback(self.on_ack)
        except Exception as error:
            self.record['transport_errors'].append('cancel request: ' + str(error))
            self.ack_at = self.now()
        try:
            if self.result_future is None:
                self.result_future = self.handle.get_result_async()
            self.result_future.add_done_callback(self.on_terminal)
        except Exception as error:
            self.record['transport_errors'].append('cancel result: ' + str(error))
            self.terminal_at = self.now()
        if self.timer is None:
            self.finish()
        else:
            self.tick()

    def on_ack(self, future):
        if self.finished or self.ack_at is not None:
            return
        self.ack_at = self.now()
        self.record['ack_elapsed_s'] = self.ack_at - self.started_at
        try:
            response = future.result()
            self.record['ack_return_code'] = response.return_code
            self.record['ack_goal_uuids'] = [uuid_values(g.goal_id) for g in response.goals_canceling]
            self.record['acknowledged'] = (type(response.return_code) is int and response.return_code == 0
                and self.record['ack_goal_uuids'] == [self.record['goal_uuid']]
                and self.record['ack_elapsed_s'] <= ACK_WAIT_S)
        except Exception as error:
            self.record['transport_errors'].append('cancel acknowledgement: ' + str(error))
        self.tick()

    def on_terminal(self, future):
        if self.finished or self.terminal_at is not None:
            return
        self.terminal_at = self.now()
        try:
            result = future.result()
            self.record['terminal_status'] = result.status
            self.record['terminal_error_code'] = self.error_code_reader(result.result)
        except Exception as error:
            self.record['transport_errors'].append('canceled terminal: ' + str(error))
        self.tick()

    def tick(self):
        if self.finished:
            return
        now = self.now()
        if self.ack_at is None and now - self.started_at >= ACK_WAIT_S:
            self.ack_at = self.started_at + ACK_WAIT_S
            self.record['transport_errors'].append('cancel acknowledgement timed out')
        if self.ack_at is None:
            return
        terminal_anchor = min(self.ack_at, self.started_at + ACK_WAIT_S)
        if self.terminal_at is None and now - terminal_anchor >= TERMINAL_WAIT_S:
            self.terminal_at = now
            self.record['transport_errors'].append('canceled terminal timed out')
        if self.terminal_at is None:
            return
        self.record['terminal_elapsed_s'] = max(0., self.terminal_at - terminal_anchor)
        self.finish()

    def finish(self):
        if self.finished:
            return
        self.record['errors'] = cancellation_errors(self.record,policy=self.policy)
        self.record['verified'] = not self.record['errors']
        self.finished = True
        if self.timer is not None:
            self.timer.cancel()
            self.node.destroy_timer(self.timer)
        self.done(self.record)

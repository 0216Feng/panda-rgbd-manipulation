"""Evidence for the first budgeted plan-only action, not controller admission."""

from threading import Lock
from time import monotonic_ns
from uuid import uuid4

POLICY = 'first_plan_only_action_transport_v1'


class PlanActionTrace:
    def __init__(self, action):
        self.action = action
        self.goal_uuid = None
        self._events = {}
        self._lock = Lock()

    def mark(self, kind, **fields):
        with self._lock:
            if kind not in self._events:
                self._events[kind] = dict(kind=kind, monotonic_ns=monotonic_ns(), **fields)

    def submit(self, client, goal, kwargs):
        from unique_identifier_msgs.msg import UUID

        if goal.planning_options.plan_only is not True:
            raise ValueError('plan transport evidence cannot submit an execution goal')
        kwargs = dict(kwargs)
        message = kwargs.get('goal_uuid')
        if message is None:
            message = UUID(uuid=list(uuid4().bytes))
            kwargs['goal_uuid'] = message
        self.goal_uuid = bytes(message.uuid).hex()
        self.mark('client_submit_entered')
        try:
            future = client.send_goal_async(goal, **kwargs)
        except Exception as error:
            self.mark('client_submit_error', error_type=type(error).__name__)
            raise
        self.mark('client_submit_returned')
        future.add_done_callback(self._goal_response)
        return future

    def _observe_handle(self, handle):
        identity = bytes(handle.goal_id.uuid).hex()
        if identity != self.goal_uuid:
            self.mark('goal_identity_mismatch', observed_uuid=identity)
            raise ValueError('plan acknowledgement UUID differs from the submitted goal')
        self.mark('goal_response', accepted=bool(handle.accepted), goal_uuid=identity)

    def _goal_response(self, future):
        try:
            self._observe_handle(future.result())
        except Exception as error:
            self.mark('goal_future_error', error_type=type(error).__name__)

    def consume_handle(self, handle, node):
        self._observe_handle(handle)
        self.mark('goal_handle_observed')
        return _PlanGoalView(handle, self, node) if handle.accepted else handle

    def _observe_result(self, future):
        try:
            msg = future.result()
            fields = dict(action_status=int(msg.status), moveit_error_code=int(msg.result.error_code.val))
        except Exception as error:
            self.mark('result_future_error', error_type=type(error).__name__)
            return
        self.mark('result_response', **fields)

    def snapshot(self, through_ns=None):
        with self._lock:
            events = [dict(event) for event in self._events.values()
                      if through_ns is None or event['monotonic_ns'] <= through_ns]
        stages = {event['kind']: event for event in events}
        if 'budget_admission_refused' in stages:
            phase = 'refused_before_submission'
        elif 'client_submit_error' in stages:
            phase = 'client_submission_error'
        elif 'goal_identity_mismatch' in stages:
            phase = 'goal_identity_mismatch'
        elif 'goal_future_error' in stages:
            phase = 'goal_future_error'
        elif 'goal_response' not in stages:
            phase = 'awaiting_goal_response' if 'client_submit_returned' in stages else 'no_submission_receipt'
        elif not stages['goal_response']['accepted']:
            phase = 'goal_rejected'
        elif 'result_response' in stages:
            phase = 'result_received'
        elif 'result_future_error' in stages or 'result_request_error' in stages:
            phase = 'result_transport_error'
        elif 'result_request_returned' in stages:
            phase = 'awaiting_result'
        else:
            phase = 'accepted_without_result_request'
        return dict(policy=POLICY, action=self.action, goal_uuid=self.goal_uuid,
                    through_monotonic_ns=through_ns, phase=phase, events=events)


class _PlanGoalView:
    def __init__(self, handle, trace, node):
        self._handle = handle
        self._trace = trace
        self._node = node

    def __getattr__(self, name):
        return getattr(self._handle, name)

    def get_result_async(self, *args, **kwargs):
        from .computation_budget import FutureGuard
        self._trace.mark('result_request_entered')
        try:
            future = self._handle.get_result_async(*args, **kwargs)
        except Exception as error:
            self._trace.mark('result_request_error', error_type=type(error).__name__)
            raise
        self._trace.mark('result_request_returned')
        future.add_done_callback(self._trace._observe_result)
        return FutureGuard(future,self._node,terminal_guard=True)

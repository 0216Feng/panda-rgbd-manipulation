"""Require an actual full scene on the transfer subscriber before planning."""
from math import isfinite
from time import monotonic_ns

TOPIC = '/monitored_planning_scene'
ENDPOINT = '/move_group/request_startup_scene_publication'
FIELD = 'startup_scene_monitor'
REACQUIRE_NS = 400_000_000
LIMIT_NS = 5_000_000_000


def verify(proof, required_ids):
    """Replay timing and graph evidence. A reply alone cannot prove delivery."""
    ids = proof['world_ids']
    attempts = proof['attempts']
    start, end = proof['start_ns'], proof['end_ns']
    if (not isinstance(attempts, list) or len(attempts) not in (1, 2)
            or not isinstance(ids, list) or ids != sorted(set(ids))
            or not set(required_ids) | {'table', 'obstacle_block'} <= set(ids)
            or type(start) is not int or type(end) is not int or not start < end <= start + LIMIT_NS
            or proof['state'] != 'READY' or proof['motion_commands'] != 0):
        raise ValueError('invalid startup scene monitor window or scope')
    for index, item in enumerate(attempts):
        sent = item['sent_ns']
        if (type(sent) is not int or not start <= sent <= end or item['matched'] != 1
                or item['publishers'] != 1 or item['servers'] != 1):
            raise ValueError('ambiguous or late startup request')
        if index == 0 and len(attempts) == 2:
            rebuilt = item['rebound_ns']
            if (type(rebuilt) is not int or not sent + REACQUIRE_NS <= rebuilt <= attempts[1]['sent_ns']
                    or 'received_ns' in item or item.get('ack_ns', rebuilt) > rebuilt):
                raise ValueError('invalid startup monitor reacquisition')
    last = attempts[-1]
    if (last.get('observed_ids') != ids or last.get('full_unattached') is not True
            or any(type(last.get(key)) is not int or not last['sent_ns'] <= last[key] <= end
                   for key in ('ack_ns', 'received_ns'))):
        raise ValueError('missing full startup monitor observation or acknowledgement')


class StartupMonitor:
    """Run on the pipeline's mutually exclusive executor, using its original deadline."""

    def __init__(self, node, journal, scene_type, trigger_type, *, now=monotonic_ns):
        self.node, self.journal, self.scene_type = node, journal, scene_type
        self.now, self.trigger_type = now, trigger_type
        self.client = node.create_client(trigger_type, ENDPOINT)
        self.timer = self.future = self.proof = None
        self.generation = 0
        self._subscribe()

    def _subscribe(self):
        self.generation += 1
        generation = self.generation

        def receive(msg):
            if self.generation != generation:
                return
            self.journal.scene(msg)
            if self.timer is None or self.future is None:
                return
            if msg.is_diff or msg.robot_state.is_diff or msg.robot_state.attached_collision_objects:
                return
            ids = sorted(obj.id for obj in msg.world.collision_objects)
            if ids == self.proof['world_ids']:
                self.proof['attempts'][-1].update(received_ns=self.now(), observed_ids=ids, full_unattached=True)

        self.subscription = self.node.create_subscription(self.scene_type, TOPIC, receive, 10)

    def begin(self, ids, on_ready):
        from rclpy.clock import Clock, ClockType

        if self.timer is not None:
            raise RuntimeError('concurrent startup monitor checks')
        self.on_ready = on_ready
        self.proof = dict(start_ns=self.now(), attempts=[], state='WAITING', motion_commands=0,
                          world_ids=sorted(ids))
        self.timer = self.node.create_timer(.02, self.poll, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.poll()

    def _detach(self):
        if self.future is not None and not self.future.done():
            self.client.remove_pending_request(self.future)
        self.future = None

    def _close(self):
        self.timer.cancel()
        self.node.destroy_timer(self.timer)
        self.timer = None
        self._detach()

    def poll(self):
        if self.timer is None:
            return
        if not self.node.active:
            self._close()
            return
        try:
            self._check()
        except (RuntimeError, ValueError, KeyError, TypeError) as error:
            self.proof.update(state='REFUSED', reason=str(error), end_ns=self.now())
            self._close()
            self.node.finish_failed('startup scene monitor: ' + str(error))
            return
        if self.proof['state'] == 'READY':
            self._close()
            self.on_ready()

    def _check(self):
        now = self.now()
        remaining = self.node.planning_scene_ready_remaining_s()
        if not isfinite(remaining) or remaining <= 0 or now - self.proof['start_ns'] >= LIMIT_NS:
            raise ValueError('original scene readiness deadline expired')
        servers = self.node.count_services(ENDPOINT)
        publishers = self.node.count_publishers(TOPIC)
        matched = self.subscription.get_publisher_count()
        counts = dict(servers=servers, publishers=publishers, matched=matched)
        self.proof['last_counts'] = counts
        if max(counts.values()) > 1:
            raise ValueError('multiple scene authorities or publishers')
        attempts = self.proof['attempts']
        if self.future is None:
            if min(counts.values()) != 1 or not self.client.service_is_ready():
                if (not attempts and self.generation == 1 and publishers == 1 and matched == 0
                        and now - self.proof['start_ns'] >= REACQUIRE_NS):
                    self._rebind(now)
                return
            attempts.append(dict(sent_ns=now, **counts))
            self.future = self.client.call_async(self.trigger_type.Request())
            return
        item = attempts[-1]
        if self.future.done() and 'ack_ns' not in item:
            reply = self.future.result()
            if reply is None or reply.success is not True:
                raise ValueError('startup publication refused')
            item['ack_ns'] = self.now()
        if 'received_ns' in item and 'ack_ns' in item and min(counts.values()) == 1:
            self.proof.update(state='READY', end_ns=self.now())
            verify(self.proof, self.node.required_planning_scene_object_ids)
            if self.node.planning_scene_ready_remaining_s() <= 0:
                raise ValueError('late startup scene proof')
        elif (self.generation == 1 and 'received_ns' not in item
              and now - item['sent_ns'] >= REACQUIRE_NS):
            item['rebound_ns'] = now
            self._rebind(now)

    def _rebind(self, now):
        self._detach()
        if not self.node.destroy_subscription(self.subscription):
            raise RuntimeError('could not retire cold subscription')
        self.proof['rebound_ns'] = now
        self._subscribe()

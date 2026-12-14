"""Default-off candidate reference for observation only; never grants motion authority."""
from math import dist, isfinite


AGE_NS = 500_000_000
ACQUIRE_NS = 1_500_000_000
RGB_SKEW_NS = 70_000_000
DEPTH_SKEW_NS = 50_000_000
REQUIRED = 3
GATE_M = .002


class ReferenceLease:
    def __init__(self, *, enabled=False):
        self.state = 'UNPRIMED' if enabled else 'DISABLED'
        self.reason = None
        self._ref = self._last = self._deadline = self._expires = self._now = None
        self._count = 0

    def _revoke(self, reason):
        self.state, self.reason = 'REVOKED', reason

    def revoke_physical_movement(self):
        if self.state=='CANDIDATE':
            self._revoke('physical_target_moved')

    def _check_clock(self, now):
        if (type(now) is not int or now <= 0 or (self._now is not None and now < self._now)):
            self._revoke('invalid_or_rolled_back_clock')
            return False
        self._now = now
        return True

    def start(self, reference, endpoint_start_ns):
        if self.state!='UNPRIMED' or not self._check_clock(endpoint_start_ns):
            return
        if (not isinstance(reference,(tuple,list)) or len(reference)!=3
                or not all(type(x) in (float,int) and isfinite(x) for x in reference)):
            self._revoke('missing_or_invalid_pre_approach_reference')
            return
        self._ref = tuple(reference)
        self._deadline = endpoint_start_ns+ACQUIRE_NS
        self._start = endpoint_start_ns
        self.state = 'PENDING'

    def tick(self, now):
        if self.state not in ('PENDING','CANDIDATE') or not self._check_clock(now):
            return
        if self.state=='PENDING' and now>=self._deadline:
            self._revoke('acquisition_timeout')
        elif self._expires is not None and now>=self._expires:
            self._revoke('stream_expired')

    def observe(self, now, stamps, center, *, overhead_refused):
        self.tick(now)
        if self.state not in ('PENDING','CANDIDATE'):
            return
        if stamps is None or center is None:
            self._revoke('missing_observation')
            return
        if (not isinstance(stamps,(list,tuple)) or len(stamps)!=3
                or any(type(t) is not int or not self._start<t<=now for t in stamps)
                or now-min(stamps)>=AGE_NS or abs(stamps[1]-stamps[2])>DEPTH_SKEW_NS
                or any(abs(stamps[0]-t)>RGB_SKEW_NS for t in stamps[1:])):
            self._revoke('stale_or_unsynchronized_observation')
            return
        if self._last is not None and not all(t>previous for t,previous in zip(stamps,self._last)):
            self._revoke('reused_or_reordered_observation')
            return
        if overhead_refused is not True:
            self._revoke('overhead_not_refused')
            return
        if (not isinstance(center,(tuple,list)) or len(center)!=3
                or not all(type(x) in (float,int) and isfinite(x) for x in center)):
            self._revoke('invalid_depth_center')
            return
        if dist(center,self._ref)>GATE_M:
            self._revoke('reference_disagreement')
            return
        self._last = tuple(stamps)
        self._expires = min(stamps)+AGE_NS
        self._count += 1
        if self._count>=REQUIRED:
            self.state = 'CANDIDATE'

    def snapshot(self, now):
        self.tick(now)
        return dict(state=self.state, reason=self.reason, accepted_triples=self._count,
                    candidate_m=list(self._ref) if self.state=='CANDIDATE' else None,
                    expires_ns=self._expires if self.state=='CANDIDATE' else None,
                    used_for_control=False, closure_authorized=False)


def baseline_from_audit(report):
    ref = report['pre_approach_rgb_reference_m']
    pairs = report['pre_approach_pairs']
    if not (report['pre_approach_rgb_stable'] and len(pairs)>=REQUIRED and all(
            p['rgb_accepted'] is True and p['depth_valid'] is True
            and p['distance_to_pre_rgb_m'] is not None
            and 0<=p['distance_to_pre_rgb_m']<=GATE_M for p in pairs)):
        return None
    return ref

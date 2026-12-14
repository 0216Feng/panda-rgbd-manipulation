"""Keep a bounded, observational history of the guarded start scene window."""

from collections import deque
from copy import deepcopy
from itertools import islice
import json
from math import isfinite


POLICY = "start_scene_readiness_trace_v1"
MAX_TRANSITIONS = 24
INITIAL_TRANSITIONS = 8
MAX_DETAIL_LENGTH = 180
MAX_MISSING_IDS = 16
MAX_REPLY_CHARS = 1024


class SceneReadinessTrace:
    """Retain early and recent observations even after truncation."""

    def __init__(self, budget_s):
        self.budget_s = budget_s
        self.initial = []
        self.recent = deque(maxlen=MAX_TRANSITIONS - INITIAL_TRANSITIONS)
        self.latest = None
        self.omitted_transitions = 0

    def record(self, event, remaining_s, *, detail="", missing=()):
        if not isfinite(remaining_s):
            return
        elapsed = round(max(0.0, self.budget_s - remaining_s), 6)
        detail = detail[:MAX_DETAIL_LENGTH]
        missing = [name[:MAX_DETAIL_LENGTH] for name in islice(missing, MAX_MISSING_IDS)]
        previous = self.latest
        if previous is not None and (previous["event"], previous["detail"], previous["missing"]) == (
            event, detail, missing
        ):
            previous["observations"] += 1
            previous["last_elapsed_s"] = elapsed
            return
        self.latest = {
            "event": event, "detail": detail, "missing": missing,
            "first_elapsed_s": elapsed, "last_elapsed_s": elapsed, "observations": 1,
        }
        if len(self.initial) < INITIAL_TRANSITIONS:
            self.initial.append(self.latest)
        else:
            self.omitted_transitions += int(len(self.recent) == self.recent.maxlen)
            self.recent.append(self.latest)

    def record_discovery_reply(self, response, remaining_s, *, policy, endpoints):
        message = getattr(response, "message", None)
        if not isinstance(message, str) or len(message) > MAX_REPLY_CHARS:
            self.record("discovery_reply", remaining_s, detail="unrecognized or oversized reply")
            return
        try:
            payload = json.loads(message)
        except (ValueError, RecursionError):
            self.record("discovery_reply", remaining_s, detail="unrecognized reply")
            return
        if isinstance(payload, dict) and payload.get("policy") == policy:
            missing = payload.get("missing")
            if (isinstance(missing, list) and len(missing) <= len(endpoints)
                    and all(isinstance(name, str) and name in endpoints for name in missing)
                    and payload.get("authority_reads_started") is False and payload.get("motion_commanded") is False
                    and getattr(response, "success", None) is (not missing)):
                self.record("discovery_reply", remaining_s,
                            detail="provider ready" if not missing else "provider missing dependencies", missing=missing)
                return
        self.record("discovery_reply", remaining_s, detail="unrecognized reply")

    def snapshot(self):
        return deepcopy({
            "policy": POLICY, "budget_s": self.budget_s, "transitions": self.initial + list(self.recent),
            "latest": self.latest, "omitted_transitions": self.omitted_transitions,
        })

"""Historical failed readback stays failed rather than using a later passing verifier."""
import hashlib
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from archive_hand_execution_checks import HAND_SOURCE, frozen_hand_checker
from test_shared_hand_execution import evidence


def source():
    return (Path(__file__).resolve().parents[1] / 'panda_manipulation/shared_hand_execution.py').read_bytes()


def test_verifier_loads_only_hash_bound_git_source():
    blob = source()
    manifest = dict(files={HAND_SOURCE: hashlib.sha256(blob).hexdigest()})
    calls = []
    checker = frozen_hand_checker('frozen', manifest, lambda commit, name: (calls.append((commit, name)) or blob))
    assert checker(evidence(native=True), native=True) == []
    assert calls == [('frozen', HAND_SOURCE)]


def test_changed_source_is_rejected_before_it_can_execute():
    blob = source()
    manifest = dict(files={HAND_SOURCE: hashlib.sha256(blob).hexdigest()})
    with pytest.raises(ValueError, match='source differs'):
        frozen_hand_checker('frozen', manifest, lambda commit, name: b'raise AssertionError("must not execute")')


def test_repaired_status_mapping_does_not_reclassify_original_guard_failure():
    blob = source()
    historical = blob.replace(b"stages, status = ['open gripper', 'close gripper', 'release gripper'], 4",
                              b"stages, status = ['open gripper', 'close gripper', 'release gripper'], 1")
    assert historical != blob
    checker = frozen_hand_checker('historical', dict(files={HAND_SOURCE: hashlib.sha256(historical).hexdigest()}),
                                  lambda commit, name: historical)
    assert checker(evidence(native=True), native=True) == [
        'Shared hand execution evidence: shared hand action or endpoint did not pass']


def test_frozen_verifier_still_rejects_aborted_results():
    blob = source()
    checker = frozen_hand_checker('frozen', dict(files={HAND_SOURCE: hashlib.sha256(blob).hexdigest()}),
                                  lambda commit, name: blob)
    result = evidence(native=True)
    result['execution_events'][1]['action_status'] = 6
    assert checker(result, native=True)

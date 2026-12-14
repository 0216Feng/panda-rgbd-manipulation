from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from audit_ranked_pregrasp_pair import RANK_FLAG, compare_configurations, frozen_benchmark_files


def test_pair_allows_only_ranking_to_change():
    shared = {'timeout_s': 240., 'controlled_target_snapshot': {'same': True}}
    compare_configurations(shared, dict(shared, **{RANK_FLAG: True}))
    compare_configurations(dict(shared, **{RANK_FLAG: False}), dict(shared, **{RANK_FLAG: True}))


@pytest.mark.parametrize('ordered,ranked', [
    ({}, {}),
    ({RANK_FLAG: True}, {RANK_FLAG: False}),
    ({RANK_FLAG: 0}, {RANK_FLAG: True}),
    ({}, {RANK_FLAG: 1}),
    ({'timeout_s': 240.}, {RANK_FLAG: True, 'timeout_s': 241.}),
    ({'controlled_target_snapshot': {}}, {RANK_FLAG: True}),
    ({'limits': {'active': True}}, {RANK_FLAG: True, 'limits': {'active': 1}}),
    ({}, {RANK_FLAG: True, 'unknown': None}),
])
def test_pair_refuses_unmatched_or_nonboolean_configuration(ordered, ranked):
    with pytest.raises(ValueError, match='pair configuration differs'):
        compare_configurations(ordered, ranked)


def test_historical_coverage_does_not_include_later_files(monkeypatch):
    import audit_ranked_pregrasp_pair as audit
    paths = b'src/pkg/code.py\0src/pkg/CMakeLists.txt\0src/pkg/manual.md\0src/pkg/__pycache__/stale.py\0'
    monkeypatch.setattr(audit.subprocess, 'check_output', lambda command, cwd: paths)
    assert frozen_benchmark_files('a'*40) == {
        'scripts/run_gazebo_physics_benchmark.py', 'src/pkg/code.py', 'src/pkg/CMakeLists.txt'}

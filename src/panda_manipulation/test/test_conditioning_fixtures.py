"""Effective joint fixtures are finite, distinct and verified after planning."""

from copy import deepcopy

import pytest

from panda_manipulation.conditioning_fixtures import (
    JOINT_FIXTURES, fixture_result_errors, joint_fixture,
)


@pytest.mark.parametrize('name', list(JOINT_FIXTURES))
def test_fixture_copies_are_finite_and_not_shared(name):
    fixture = joint_fixture(name)
    assert fixture_result_errors(fixture, fixture) == []
    fixture['start_positions'][0] += 0.1
    assert fixture != joint_fixture(name)


def test_fixture_names_are_distinct_and_preserve_original_default():
    original = ('baseline', 'mirrored', 'wide')
    assert len({tuple(joint_fixture(name)['goal_positions']) for name in original}) == 3
    legacy = [name for name in JOINT_FIXTURES if not name.startswith(("v13s_", "v13q_"))]
    assert len({tuple(joint_fixture(name)['goal_positions']) for name in legacy}) == 43
    prior = [name for name in JOINT_FIXTURES if not name.startswith("v13q_")]
    assert len({tuple(joint_fixture(name)['goal_positions']) for name in prior}) == 123
    assert len({tuple(joint_fixture(name)['goal_positions']) for name in JOINT_FIXTURES}) == 203
    assert joint_fixture('baseline')['start_positions'] == [0, -.785, 0, -2.356, 0, 1.571, .785]
    with pytest.raises(ValueError):
        joint_fixture('unknown')


@pytest.mark.parametrize('value', [None, [], [0] * 6, [float('nan')] * 7,
                                  [float('inf')] * 7, [True] * 7, [0] * 7])
def test_native_missing_or_changed_fixture_fails_closed(value):
    expected = joint_fixture('baseline')
    actual = deepcopy(expected)
    actual['goal_positions'] = value
    assert fixture_result_errors(actual, expected)


def test_round_trip_respects_six_digit_native_precision():
    expected = joint_fixture('wide')
    actual = deepcopy(expected)
    actual['goal_positions'][0] += 0.0000004
    assert fixture_result_errors(actual, expected) == []

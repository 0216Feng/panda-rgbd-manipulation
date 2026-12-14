from copy import deepcopy

import pytest

from panda_manipulation import lateral_endpoint_probe as probe
from panda_manipulation.endpoint_survey import CONTACT_SPEC


def test_negative_y_acquisition_does_not_change_survey_geometry_or_qualify():
    plan = probe.plan('a' * 40, 'b' * 32)
    binding = probe.source_capture_binding(plan, probe.SCENE)
    assert binding['placement_goal_xy'] == [.5, -.3]
    assert binding['source_commit'] == 'a' * 40
    assert binding['qualification_input_allowed'] is False
    assert binding['endpoint_survey_spec'] == CONTACT_SPEC
    assert [source['scene_id'] for source in plan['body']['sources']] == [probe.SCENE]


@pytest.mark.parametrize('fault', ('wrong_scene', 'tampered_goal', 'qualification'))
def test_negative_y_source_refuses_repurposed_or_tampered_plans(fault):
    frozen = deepcopy(probe.plan('a' * 40, 'b' * 32))
    scene = probe.SCENE
    if fault == 'wrong_scene':
        scene = 'obstacle.center_tall_barrier.01'
    elif fault == 'tampered_goal':
        frozen['body']['parent_plan']['body']['placement_goal_xy'][1] = .3
    else:
        frozen['body']['qualification_input_allowed'] = True
    with pytest.raises(ValueError, match='source declaration differs'):
        probe.source_capture_binding(frozen, scene)

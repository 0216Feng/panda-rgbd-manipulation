import pytest

from check_measured_release import object_models, read_open
from panda_manipulation.geometry import PoseSpec, Vector3, quaternion_from_euler
from replay_loaded_descent import support_extent


def test_release_models_do_not_move_horizontal_goal():
    pose = PoseSpec('world',Vector3(.5,-.3,.761),quaternion_from_euler(.01,.02,-2.35))
    models = object_models(pose.as_dict())
    for model in models.values():
        assert model['position']['x'] == .5
        assert model['position']['y'] == -.3
    for key in ('tilted_on_table','upright_on_table'):
        model = models[key]
        assert model['position']['z']==pytest.approx(support_extent(model,[.05,.05,.08]))


def test_opening_log_must_report_each_sample_and_strict_contacts():
    assert read_open('OPEN 0 0 1 panda_leftfinger/target_cube\nOPEN 1 0 0',['0','1'])['0']['strict_collision']
    with pytest.raises(ValueError):
        read_open('OPEN 0 0 1',['0'])
    with pytest.raises(ValueError):
        read_open('OPEN 0 0 0',['0','1'])

import json

import pytest

from audit_live_depth_comparison import support_timeline, verify_world_lineage
from audit_overhead_reference import digest


def row(time, z, a=None, b=None):
    value = dict(elapsed_ns=time, pose={'position': {'z': z}})
    if a and b:
        value['contact_witness'] = {'contacts': [{'collision1': {'name': a}, 'collision2': {'name': b}}]}
    return value


def test_support_timeline_tracks_exact_unordered_pair():
    target = 'target_cube::target_link::collision'
    table = 'work_table::table_top::collision'
    trace = dict(object_reference={'pose': {'position': {'z': .76}}}, samples=[
        row(10, .76, target, table), row(20, .761, table, target),
        row(30, .762, target, 'panda::panda_leftfinger'), row(40, .769),
    ])
    result = support_timeline(trace, 40)
    assert result['table_contact_witnesses'] == 2
    assert result['last_observed_table_contact_sample_ns'] == 20
    assert result['rotation_crossing_sample_ns'] == 40
    assert result['rise_at_rotation_crossing_m'] == pytest.approx(.009)
    assert support_timeline(trace, None)['rise_at_rotation_crossing_m'] is None


def test_missing_support_witness_does_not_imply_separation_time():
    trace = dict(object_reference={'pose': {'position': {'z': .76}}}, samples=[row(10, .76)])
    assert support_timeline(trace, None)['last_observed_table_contact_sample_ns'] is None


def test_world_lineage_checks_each_sensor_artifact(tmp_path):
    parent = 'screened'
    for binding,world in (('side_world_binding.json','side_metric_world.sdf'),
                          ('near_top_binding.json','dual_camera_world.sdf')):
        (tmp_path/world).write_text(world)
        derived = digest(tmp_path/world)
        (tmp_path/binding).write_text(json.dumps(dict(source_sha256=parent,
            derived_sha256=derived,collision_geometry_unchanged=True)))
        parent = derived
    plan = dict(world_sha256=parent)
    verify_world_lineage(tmp_path,plan,'screened')
    (tmp_path/'side_metric_world.sdf').write_text('unbound')
    with pytest.raises(ValueError,match='does not descend'):
        verify_world_lineage(tmp_path,plan,'screened')

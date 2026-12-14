import pytest

from audit_lift_motion_trace import screened_branch_allowed


@pytest.mark.parametrize('offset', [-6.,3.])
def test_world_y_requires_own_plan_and_nominal_traced_lift(offset):
    branch = dict(tilt_deg=20.,world_y_offset_mm=offset)
    options = dict(live_world_y_plan_sha256='receipt',trace_lift_contact=True,prepared_closure_checker=True)
    assert screened_branch_allowed(options,branch)
    assert not screened_branch_allowed(dict(options,live_depth_plan_sha256='other',
        trace_lift_contact=False),branch)
    assert not screened_branch_allowed(dict(options,gazebo_transfer_probe=True),branch)
    assert not screened_branch_allowed(dict(options,gazebo_lift_hold=True),branch)
    assert not screened_branch_allowed(options,dict(branch,depth_offset_mm=-3.))
    assert not screened_branch_allowed(dict(live_depth_plan_sha256='depth'),branch)


def test_world_y_transfer_binding_rejects_duplicates_and_other_offsets():
    hashes = [str(i)*64 for i in (1,2,3)]
    plan = dict(live_world_y_plan_sha256='plan',trace_lift_contact=True,prepared_closure_checker=True,
                gazebo_transfer_probe=True,world_y_transfer_repeat_binding=dict(plan_sha256='plan',
                    results_sha256=hashes,traces_sha256=hashes))
    assert screened_branch_allowed(plan,dict(tilt_deg=20.,world_y_offset_mm=-6.))
    assert not screened_branch_allowed(plan,dict(tilt_deg=20.,world_y_offset_mm=3.))
    plan['world_y_transfer_repeat_binding']['traces_sha256'] = [hashes[0]]*3
    assert not screened_branch_allowed(plan,dict(tilt_deg=20.,world_y_offset_mm=-6.))

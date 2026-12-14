from copy import deepcopy
import json
from types import SimpleNamespace
import numpy as np
import pytest
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from audit_isolated_acceleration import reconstruct,w


def sample():
    ref=RobotTrajectory();ref.joint_trajectory.joint_names=w.ARM
    for i,(q,v) in enumerate(zip([0,.00001,.00004,.00007,.00008],[0,.001,.002,.001,0],strict=True)):
        p=JointTrajectoryPoint(positions=[float(q)]*7,velocities=[float(v)]*7,accelerations=[1e8 if i==1 else 0.]*7)
        w.set_time(p,i*20_000_000);ref.joint_trajectory.points.append(p)
    return ref,np.ones((7,3))


def test_only_isolated_knot_derivative_changes():
    ref,caps=sample();before=deepcopy(ref);fixed,proof=reconstruct(ref,caps)
    assert ref==before and proof['knot']==1 and proof['reference_segment_hull_bound_rad']<=1e-5
    assert np.allclose(fixed.joint_trajectory.points[1].accelerations,[.05]*7)
    fixed.joint_trajectory.points[1].accelerations=ref.joint_trajectory.points[1].accelerations
    assert fixed==before


@pytest.mark.parametrize('mutation',['clean','two','endpoint','curved','reverse','overspeed'])
def test_not_a_general_derivative_clamp(mutation):
    ref,caps=sample();pts=ref.joint_trajectory.points
    if mutation=='clean':pts[1].accelerations=[0.]*7
    if mutation=='two':pts[2].accelerations=[1e6]*7
    if mutation=='endpoint':pts[0].accelerations=pts[1].accelerations;pts[1].accelerations=[0.]*7
    if mutation=='curved':pts[2].positions[2]+=.01
    if mutation=='reverse':pts[2].positions=[-.2]*7
    if mutation=='overspeed':pts[2].velocities=[2.]*7
    with pytest.raises(ValueError):reconstruct(ref,caps)


@pytest.mark.parametrize('reject',[False,True])
def test_reconstruction_must_pass_independent_guard(monkeypatch,reject):
    from panda_manipulation import calibrated_suffix,isolated_acceleration as repair
    from panda_manipulation import transfer_spline_projection as projection,transfer_dispatch_guard
    from panda_manipulation.shared_arm_timing import trajectory_digest
    from panda_manipulation.projection_refusal import PREFIX
    ref,caps=sample()
    reason=PREFIX+json.dumps([dict(stretch_milli=s,infeasible_joint='panda_joint1') for s in w.STRETCH_PROFILES_MILLI])
    event=dict(phase='ATTACHED_TRANSFER',step='ompl_to_pre_place',sequence=1,errors=[],
        executed=False,controller_commanded=False,path_constraints_checked=True,
        source_expected={},retimed_trajectory_sha256=trajectory_digest(ref))
    op=calibrated_suffix.Execution.__new__(calibrated_suffix.Execution)
    budget=SimpleNamespace(admit=lambda _:40.,check=lambda:40.)
    op.node=SimpleNamespace(active=True,enable_flat_transfer_spline_projection=True,enable_acceleration_repair=True,
        private_loaded_execution=op,arm_action_deadline_events=[],arm_timing_events=[event],computation_budget=budget)
    calls=[];approved=[];errors=[]
    def project(node,source,yes,no,*,calibrated_rest):
        calls.append(source)
        if len(calls)==1:no(reason)
        else:yes(source,dict(duration_ns=80_000_000,source_sha256=trajectory_digest(source)))
    def guard(node,cmd,constraints,scope,yes,no):
        if reject:no('independent guard refused')
        else:yes(dict())
    monkeypatch.setattr(repair,'configured_caps',lambda:caps)
    monkeypatch.setattr(projection,'project_async',project);monkeypatch.setattr(projection,'verify_async',guard)
    monkeypatch.setattr(transfer_dispatch_guard,'record_path',lambda e,c:[])
    op.await_retimed=lambda e,c,ready,failed:approved.append(c)
    op.schedule_retimed(event,ref,None,None,errors.append)
    assert len(calls)==2 and calls[0]!=calls[1]
    assert event['acceleration_repair']['refused_event']['projection_refused_reference']['reason']==reason
    assert bool(errors)==reject and bool(approved)!=reject


def test_unused_and_missing_repair_are_not_interchangeable():
    from panda_manipulation.isolated_acceleration import verify_repair
    task=dict(enable_acceleration_repair=True,arm_timing_events=[],computation_budget=dict(events=[]))
    verify_repair(task)
    task['computation_budget']['events'].append(dict(kind='admission',label='isolated_acceleration_reconstruction'))
    with pytest.raises(ValueError,match='missing repair'):verify_repair(task)

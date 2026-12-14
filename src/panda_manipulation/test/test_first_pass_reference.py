from copy import deepcopy
import pytest
from panda_manipulation.first_pass_reference import bind,line_error,unpacked
from panda_manipulation.shared_arm_timing import trajectory_digest
from panda_manipulation.first_pass_reference import classify,checked_selection
from test_carry_time_law import fixture


def test_two_real_sources_remain_distinguishable():
    a=fixture();b=deepcopy(a);b.joint_trajectory.points[1].accelerations=[1e8]*7
    da,db=map(trajectory_digest,(a,b))
    event=dict(phase='ATTACHED_TRANSFER',step='ompl_to_pre_place',executed=False,controller_commanded=False,
               path_constraints_checked=True,input_trajectory_sha256=da,retimed_trajectory_sha256=db,errors=[])
    audit=dict(input_trajectory_sha256=da,preview_passed=True)
    proof=bind(a,b,event,audit)
    assert da!=db and trajectory_digest(unpacked(proof['first_cdr']))==da
    assert trajectory_digest(unpacked(proof['second_cdr']))==db
    for key,value in [('controller_commanded',True),('path_constraints_checked',False),('input_trajectory_sha256',db)]:
        with pytest.raises(ValueError):bind(a,b,dict(event,**{key:value}),audit)


@pytest.mark.parametrize('bad',['curved','endpoint','reverse','joint_names'])
def test_same_endpoints_alone_do_not_admit_a_new_reference(bad):
    a=fixture();b=deepcopy(a);pts=b.joint_trajectory.points
    if bad=='curved':pts[1].positions[1]+=.00001
    if bad=='endpoint':pts[-1].positions[1]+=.00001
    if bad=='reverse':pts[2].positions=[.005]*7
    if bad=='joint_names':b.joint_trajectory.joint_names=list(reversed(b.joint_trajectory.joint_names))
    with pytest.raises(ValueError):line_error(a,b)


@pytest.mark.parametrize('geometry,branch',[('line','first'),('bent','second'),('backtrack','second')])
def test_selector_regrades_whole_path_before_projection(geometry,branch):
    a=fixture();b=deepcopy(a)
    if geometry=='bent':a.joint_trajectory.points[1].positions[3]+=.02
    if geometry=='backtrack':b.joint_trajectory.points[2].positions=[.005]*7
    da,db=map(trajectory_digest,(a,b))
    event=dict(phase='ATTACHED_TRANSFER',step='ompl_to_pre_place',executed=False,controller_commanded=False,
               path_constraints_checked=True,input_trajectory_sha256=da,retimed_trajectory_sha256=db,errors=[])
    record=bind(a,b,event,dict(preview_passed=True,input_trajectory_sha256=da),select=True)
    assert checked_selection(record,a,b)==branch
    with pytest.raises(ValueError):checked_selection(dict(record,selected='other'),a,b)
    b.joint_trajectory.points[-1].positions[0]+=.01
    with pytest.raises(ValueError):classify(a,b)


@pytest.mark.parametrize('bent',[True,False])
@pytest.mark.parametrize('refuse_at',['projection','independent_guard'])
def test_refusal_never_tries_the_other_reference(monkeypatch,bent,refuse_at):
    from types import SimpleNamespace as NS
    from panda_manipulation import calibrated_suffix,transfer_spline_projection as projection
    from panda_manipulation.first_pass_reference import verify_selection
    a=fixture();b=deepcopy(a)
    if bent:a.joint_trajectory.points[1].positions[3]+=.02
    else:b.joint_trajectory.points[1].accelerations=[2.]*7
    da,db=map(trajectory_digest,(a,b))
    e=dict(phase='ATTACHED_TRANSFER',step='ompl_to_pre_place',executed=False,controller_commanded=False,sequence=1,
           timing={'timing_raw_start_velocities':list(b.joint_trajectory.points[0].velocities)},
           path_constraints_checked=True,input_trajectory_sha256=da,retimed_trajectory_sha256=db,errors=[],source_expected={})
    budget_log=[]
    node=NS(active=True,select_projection_reference=True,enable_flat_transfer_spline_projection=True,
            arm_timing_events=[e],arm_action_deadline_events=[],
            computation_budget=NS(admit=lambda label:budget_log.append(dict(kind='admission',label=label,consumed_s=3.)),check=lambda:37.))
    op=calibrated_suffix.Execution.__new__(calibrated_suffix.Execution)
    node.private_loaded_execution=op;op.node=node;op.tail=(a,None);op.audit=dict(preview_passed=True,input_trajectory_sha256=da)
    calls=[];errors=[]
    def project(n,src,ok,fail,*,calibrated_rest):
        assert calibrated_rest
        calls.append(src)
        if refuse_at=='projection':fail('projection')
        else:ok(src,dict(duration_ns=100,source_sha256=trajectory_digest(src)))
    monkeypatch.setattr(projection,'project_async',project)
    monkeypatch.setattr(projection,'verify_async',lambda n,c,pc,scope,ok,fail:fail('independent_guard'))
    op.schedule_retimed(e,b,None,lambda _:pytest.fail('unexpected dispatch'),errors.append)
    assert calls==[b if bent else a] and errors==[refuse_at]
    task=dict(select_projection_reference=True,arm_timing_events=[e],calibrated_suffix_audit=op.audit,
              computation_budget=dict(limit_s=40.,events=budget_log),final_state='FAILED')
    assert verify_selection(task)==('second' if bent else 'first')
    with pytest.raises(ValueError):verify_selection(dict(task,select_projection_reference=False))
    budget_log.append(deepcopy(budget_log[0]))
    with pytest.raises(ValueError):verify_selection(task)

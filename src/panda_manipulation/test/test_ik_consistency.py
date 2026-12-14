from copy import deepcopy
from types import SimpleNamespace as NS
from pathlib import Path

import pytest
from panda_manipulation import ik_consistency as consistency
from panda_manipulation.pick_plan_pipeline import PANDA_JOINT_LIMITS
from panda_manipulation.wrist_seed import load_model
from panda_manipulation.payload_prediction import call_prediction
from panda_manipulation.payload_contact_session import scene_snapshot
from panda_manipulation.shared_payload_contact import phase_acm
from rosidl_runtime_py.set_message import set_message_fields
from test_payload_prediction import fixture as prediction_fixture

ARM=consistency.ARM
HOME=[0.,-.785,0.,-2.356,0.,1.571,.785]
MODEL=load_model(Path(__file__).resolve().parents[1]/'urdf/panda_balanced.urdf.xacro')
DOMAINS=MODEL['variable_domains']


def response(enabled=False,valid=False,seed=.785,solution=.805):
    return NS(ik_consistency_applied=enabled,ik_consistency_seed_joint7=seed if enabled else 0.,
        ik_consistency_lower_bounds=list(DOMAINS['lower_bounds']) if enabled else [],
        ik_consistency_upper_bounds=list(DOMAINS['upper_bounds']) if enabled else [],
        ik_consistency_limits=[b-a for a,b in zip(DOMAINS['lower_bounds'],DOMAINS['upper_bounds'])][:6]+[.05] if enabled else [],
        ik_consistency_solution_available=valid,ik_consistency_solution_joint7=solution if valid else 0.,
        ik_consistency_solution_delta_rad=abs(solution-seed) if valid else 0.,ik_consistency_verified=valid)


def request(window=.05):
    return dict(mode=0,source_phase='READY_WORLD',phase='ATTACHED_DESCENT',ik_joint7_consistency_rad=window,
        start_state=dict(joint_state=dict(name=ARM+consistency.FINGERS,position=HOME+[.024,.024])))


@pytest.mark.parametrize('mode',[0,1,2])
def test_disabled_transport_stays_unavailable_for_legacy_predictions(mode):
    value=consistency.observation(response());query=request(0.);query['mode']=mode
    assert consistency.errors(value,query,dict(valid=True),mode==0)==[]
    assert value['seed_joint7'] is None and value['solution_joint7'] is None and value['solution_delta_rad'] is None


def test_failed_consistent_ik_keeps_no_solution_and_allows_zero_collision_callbacks():
    value=consistency.observation(response(True,False))
    assert consistency.errors(value,request(),dict(valid=False,failure_stage='ik'),True,model=MODEL)==[]
    assert value['solution_delta_rad'] is None and not value['verified']


def test_actual_solution_delta_is_verified_against_request_and_returned_state():
    value=consistency.observation(response(True,True))
    assert consistency.errors(value,request(),dict(valid=True),True,.805,model=MODEL)==[]
    assert consistency.errors(value,request(),dict(valid=True),True,.815,model=MODEL)


def test_success_cannot_hide_both_solver_and_consistency_application():
    value=consistency.observation(response())
    assert consistency.errors(value,request(),dict(valid=True),False)


@pytest.mark.parametrize('damage',['window','nan_window','bool_window','mode','phase','source','application','bool_applied',
    'seed','vector','full_domains','bounds','available','delta','verified','far','modulo','bool_limit'])
def test_inconsistent_or_ignored_window_cannot_be_accepted(damage):
    value=consistency.observation(response(True,True));query=request();audit=dict(valid=True)
    if damage=='window':query['ik_joint7_consistency_rad']=.06
    elif damage=='nan_window':query['ik_joint7_consistency_rad']=float('nan')
    elif damage=='bool_window':query['ik_joint7_consistency_rad']=False
    elif damage=='mode':query['mode']=1
    elif damage=='phase':query['phase']='ATTACHED_LIFT'
    elif damage=='source':query['source_phase']='ATTACHED_TRANSFER'
    elif damage=='application':value['applied']=False
    elif damage=='bool_applied':value['applied']=1
    elif damage=='seed':value['seed_joint7']+=.01
    elif damage=='vector':value['limits'][-1]=.1
    elif damage=='full_domains':value['limits'][0]=.1
    elif damage=='bounds':value['lower_bounds'][6]-=.01
    elif damage=='available':value['solution_available']=False
    elif damage=='delta':value['solution_delta_rad']+=.01
    elif damage=='verified':value['verified']=False
    elif damage=='far':
        value.update(solution_joint7=1.,solution_delta_rad=abs(1.-.785),verified=True)
    elif damage=='modulo':
        query['start_state']['joint_state']['position'][6]=-2.788602265763331
        value.update(seed_joint7=-2.788602265763331,solution_joint7=2.8,
            solution_delta_rad=abs(2.8+2.788602265763331),verified=True)
    else:value['limits'][0]=True
    assert consistency.errors(value,query,audit,True,model=MODEL)


@pytest.mark.parametrize('field,value',[('seed_joint7',.1),('solution_joint7',.1),('solution_delta_rad',.1)])
def test_disabled_or_unavailable_transport_cannot_invent_measurements(field,value):
    raw=response();setattr(raw,'ik_consistency_'+field,value)
    with pytest.raises(ValueError):consistency.observation(raw)


@pytest.mark.parametrize('value',[False,float('nan'),float('inf')])
def test_transport_defaults_do_not_hide_invalid_scalar_types(value):
    raw=response();raw.ik_consistency_seed_joint7=value
    with pytest.raises(ValueError):consistency.observation(raw)


def pipeline_fixture():
    n,q,r=prediction_fixture('ATTACHED_DESCENT')
    n.payload_contact_session.phase=q.source_phase='READY_WORLD'
    set_message_fields(r.source_scope.allowed_collision_matrix,
        phase_acm(scene_snapshot(r.source_scope)['allowed_collision_matrix'],'READY_WORLD'))
    n.payload_contact_session.expected=scene_snapshot(r.source_scope)
    n.payload_contact_session.events=[dict(sequence=1,phase='READY_WORLD',expected=scene_snapshot(r.source_scope),
        apply_acknowledged=True,errors=[])]
    q.start_state.joint_state.position=HOME+[.024,.024]
    r.solution=deepcopy(q.start_state);r.solution.joint_state.position[6]=.805
    q.ik_joint7_consistency_rad=.05
    raw=response(True,True)
    for key,value in vars(raw).items():setattr(r,key,value)
    n.failures=[];n.finish_failed=n.failures.append;n.payload_prediction_client=object()
    n.wrist_seed_model=deepcopy(MODEL)
    n.call_place_precheck_service=lambda client,query,success,failed,timeout_s:success(r)
    return n,q,r


def test_client_records_real_consistency_and_accepts_only_matching_returned_state():
    n,q,r=pipeline_fixture();done=[];failed=[]
    call_prediction(n,q,{},done.append,failed.append)
    assert done and not failed and not n.failures
    event=n.private_prediction_events[0]
    assert event['ik_consistency']['verified'] and event['ik_consistency_validation_errors']==[]


@pytest.mark.parametrize('damage',['ignored','robotstate','metadata'])
def test_client_stops_instead_of_retrying_bad_consistency_evidence(damage):
    n,q,r=pipeline_fixture();failed=[]
    if damage=='ignored':r.ik_consistency_applied=False;r.ik_consistency_seed_joint7=0.
    elif damage=='robotstate':r.solution.joint_state.position[6]=.9
    else:r.ik_consistency_solution_delta_rad=.001
    call_prediction(n,q,{},lambda _:pytest.fail('bad constraint accepted'),failed.append)
    assert n.failures and not failed


def test_actual_joint4_domain_is_not_the_separate_conservative_quality_table():
    before=deepcopy(PANDA_JOINT_LIMITS)
    assert DOMAINS['upper_bounds'][3]==.0175 and PANDA_JOINT_LIMITS['panda_joint4'][1]==-.0698
    value=consistency.observation(response(True,False))
    assert abs(value['limits'][3]-3.0893)<1e-12
    assert consistency.errors(value,request(),dict(valid=False,failure_stage='ik'),True,model=MODEL)==[]
    assert PANDA_JOINT_LIMITS==before


def test_positive_consistency_requires_source_model_but_disabled_legacy_does_not():
    enabled=consistency.observation(response(True,False))
    assert consistency.errors(enabled,request(),dict(valid=False,failure_stage='ik'),True)
    assert consistency.errors(consistency.observation(response()),request(0.),dict(valid=True),True)==[]

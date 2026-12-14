from copy import deepcopy
from types import SimpleNamespace as NS

import pytest

from panda_manipulation import private_loaded_reverse as loaded,open_reverse_branch as reverse
from panda_manipulation.pick_plan_pipeline import normalized_joint_limit_margin

HOME=[0.,-.785,0.,-2.356,0.,1.571,.785]


def fixture():
    events=[];seeds=[];candidate_id='flat_candidate'
    def event(mode,phase,failed=False):
        sequence=len(events)+1
        events.append(dict(sequence=sequence,mode=mode,phase=phase,source_phase='APPROACH_WORLD',executed=False,
            request=dict(mode=mode,phase=phase,source_phase='APPROACH_WORLD'),wall_time_s=.02,fraction=1.,
            errors=['private OMPL planning failed'] if failed else [],source_validation_errors=[],
            diagnostic_validation_errors=[],goal_clearance_validation_errors=[],
            source_acquisition_report=dict(valid=not failed,failure_stage='planning' if failed else '')))
        return dict(private_prediction_sequence=sequence)
    for i in range(3):
        positions=HOME[:];positions[0]=.25 if i==2 else 0.
        if i==1:positions[3]=-.0698
        margin=normalized_joint_limit_margin(loaded.ARM,positions)
        ik=event(0,'ATTACHED_DESCENT');path=event(1,'ATTACHED_DESCENT')
        path.update(joint_names=loaded.ARM[:],joint_positions=[positions[:],positions[:]],fraction=1.,joint_limit_margin=margin)
        seed=dict(seed_index=i,executed=False,reverse_valid=i!=1,ik=ik,reverse=path,joint_limit_margin=margin)
        if i!=1:seed.update(pre_grasp_joint_names=loaded.ARM[:],pre_grasp_joint_positions=positions[:])
        seeds.append(seed)
    attempts=[]
    for index,stage,phase in [(0,'home','FINISHED_WORLD'),(2,'transfer','ATTACHED_TRANSFER')]:
        check=event(2,phase,True);check.update(stage=stage,success=False,executed=False)
        attempts.append(dict(seed_index=index,success=False,executed=False,checks=[check],
            loaded_state_max_joint_delta_rad=0. if index==0 else .25))
    audit=dict(policy=loaded.POLICY,spec=deepcopy(loaded.SPEC),scope='nominal_precheck',completed=True,
        candidate_id=candidate_id,initial_joint_names=loaded.ARM+loaded.FINGERS,initial_joint_positions=HOME+[.024]*2,reports=seeds)
    report=dict(stage='private_reverse_place_branch',executed=False,success=False,nominal_payload_attached=True,
        probe_audit_index=0,seed_checks=deepcopy(seeds),attempts=attempts)
    node=NS(loaded_reverse_branch_policy=loaded.POLICY,loaded_reverse_probe_audits=[audit],private_prediction_events=events,
        grasp_candidate_prevalidation_min_joint_limit_margin=.01)
    return node,report,candidate_id


def test_owned_exhausted_branches_are_typed_rejections_not_success_or_transport_failure():
    node,report,candidate=fixture();before=deepcopy(report)
    assert loaded.nominal_branch_geometric_rejection(node,report,candidate) is True
    assert report==before and report['success'] is False
    value=dict(candidate_id=candidate,preclose_approach_check=dict(success=True),loaded_path_checks=[report])
    assert reverse.forward_geometric_rejection(node,value) is True


def test_owned_loaded_aggregate_can_retain_a_scoped_transfer_sample_cap():
    from panda_manipulation.prediction_source_contract import POLICY,TRANSFER_CAPACITY_STAGE,TRANSFER_CAPACITY_REASON
    node,report,candidate=fixture();event=node.private_prediction_events[-1]
    event['errors']=[TRANSFER_CAPACITY_REASON]
    event['source_acquisition_report'].update(valid=False,failure_stage=TRANSFER_CAPACITY_STAGE,
        source_acquisition=POLICY,source_snapshot_received=True,source_is_diff=False,source_components=1023,
        source_acquisition_wall_s=.002,planning_budget_s=5.)
    assert loaded.nominal_branch_geometric_rejection(node,report,candidate)
    event['source_acquisition_report']['failure_stage']='budget'
    assert not loaded.nominal_branch_geometric_rejection(node,report,candidate)


@pytest.mark.parametrize('damage',['candidate','index','scope','incomplete','seed_copy','missing_branch','order','executed',
    'promoted','rpc','phase','source','diagnostic','goal_clearance','wall_time','margin','nan','missing_leaf','untyped'])
def test_aggregate_must_bind_complete_owned_seeds_and_every_failed_branch(damage):
    node,report,candidate=fixture();event=node.private_prediction_events[-1]
    if damage=='candidate':candidate='other'
    elif damage=='index':report['probe_audit_index']=True
    elif damage=='scope':node.loaded_reverse_probe_audits[0]['scope']='measured_execution'
    elif damage=='incomplete':node.loaded_reverse_probe_audits[0]['completed']=False
    elif damage=='seed_copy':report['seed_checks'][0]['reverse_valid']=False
    elif damage=='missing_branch':report['attempts'].pop()
    elif damage=='order':report['attempts'].reverse()
    elif damage=='executed':report['attempts'][0]['executed']=True
    elif damage=='promoted':report['attempts'][0]['success']=True
    elif damage=='rpc':event['errors']=['service timed out']
    elif damage=='phase':event['phase']='FINISHED_WORLD'
    elif damage=='source':event['source_validation_errors']=['source mismatch']
    elif damage=='diagnostic':event['diagnostic_validation_errors']=['malformed diagnostics']
    elif damage=='goal_clearance':event['goal_clearance_validation_errors']=['unknown clearance']
    elif damage=='wall_time':event['wall_time_s']=7.
    elif damage in ('margin','nan'):
        for seeds in (report['seed_checks'],node.loaded_reverse_probe_audits[0]['reports']):
            seeds[0]['reverse']['joint_limit_margin']=float('nan') if damage=='nan' else 0.
    elif damage=='missing_leaf':report['attempts'][0]['checks']=[]
    else:report['attempts'][0]['checks'][-1]['stage']='unknown'
    assert loaded.nominal_branch_geometric_rejection(node,report,candidate) is False


def test_forward_owner_continues_only_inside_existing_seed_search_after_bound_rejection():
    node,report,candidate=fixture();calls=[];node.finish_failed=lambda reason:calls.append(('failed',reason))
    result=dict(candidate_id=candidate,preclose_approach_check=dict(success=True),preclose_approach_valid=True,
        place_endpoint_valid=True,loaded_path_valid=False,feasible=False,loaded_path_checks=[report],reason='all branches rejected')
    search=reverse.Search.__new__(reverse.Search);search.node=node;search.result=result;search.awaiting_forward=True
    search.audit=dict(attempts=[{}]);search.next=lambda reason:calls.append(('next',reason))
    assert search.forward_complete() is True and calls==[('next','all branches rejected')]
    assert search.audit['attempts'][0]['forward']['candidate_id']==candidate


def test_complete_probe_with_only_typed_ik_rejections_can_exhaust_without_branches():
    node,report,candidate=fixture()
    for seed in node.loaded_reverse_probe_audits[0]['reports']:
        event=node.private_prediction_events[seed['ik']['private_prediction_sequence']-1]
        event['errors']=['private collision-aware IK failed'];event['source_acquisition_report'].update(valid=False,failure_stage='ik')
        seed['reverse_valid']=False;seed['reverse']={}
    report['seed_checks']=deepcopy(node.loaded_reverse_probe_audits[0]['reports']);report['attempts']=[]
    assert loaded.nominal_branch_geometric_rejection(node,report,candidate) is True


def quality_fixture():
    node,report,candidate=fixture();node.place_transfer_max_joint_path_length=4.5;node.release_retreat_max_joint_path_length=1.5
    leaf=report['attempts'][-1]['checks'][-1];event=node.private_prediction_events[-1]
    far=HOME[:];far[0]=2.5
    leaf.update(joint_path_length_rad=5.,quality_rejection=dict(kind='joint_path_length',value=5.,limit=4.5),
        quality_path_witness=dict(joint_names=loaded.ARM[:],positions=[HOME[:],far,HOME[:]]))
    event.update(errors=[],fraction=1.,source_acquisition_report=dict(valid=True,failure_stage=''))
    return node,report,candidate


def test_bounded_quality_rejection_requires_raw_path_and_keeps_original_limit():
    node,report,candidate=quality_fixture();before=deepcopy(report)
    assert loaded.nominal_branch_geometric_rejection(node,report,candidate)
    assert report==before and report['attempts'][-1]['checks'][-1]['quality_rejection']['limit']==4.5


@pytest.mark.parametrize('damage',['missing_path','wrong_path','nan','limit','value','source','diagnostic','mode','phase','rpc'])
def test_quality_metadata_cannot_replace_a_verified_bounded_path_rejection(damage):
    node,report,candidate=quality_fixture();leaf=report['attempts'][-1]['checks'][-1];event=node.private_prediction_events[-1]
    if damage=='missing_path':leaf.pop('quality_path_witness')
    elif damage=='wrong_path':leaf['quality_path_witness']['positions'][1][0]=1.
    elif damage=='nan':leaf['quality_path_witness']['positions'][1][0]=float('nan')
    elif damage=='limit':leaf['quality_rejection']['limit']=5.5
    elif damage=='value':leaf['quality_rejection']['value']=leaf['joint_path_length_rad']=4.9
    elif damage=='source':event['source_validation_errors']=['source mismatch']
    elif damage=='diagnostic':event['diagnostic_validation_errors']=['bad reply']
    elif damage=='mode':event['request']['mode']=0
    elif damage=='phase':event['request']['source_phase']='READY_WORLD'
    else:event['errors']=['service timed out']
    assert not loaded.nominal_branch_geometric_rejection(node,report,candidate)


def test_actual_quality_rejection_retains_path_without_sending_a_motion():
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from panda_manipulation.loaded_path_precheck import LoadedPathPrecheck
    path=RobotTrajectory();path.joint_trajectory.joint_names=loaded.ARM[:]
    far=HOME[:];far[0]=2.5;rows=[HOME[:],far,HOME[:]]
    path.joint_trajectory.points=[JointTrajectoryPoint(positions=row) for row in rows]
    calls=[];check=LoadedPathPrecheck(NS(),{},None,lambda *args:calls.append(args));report=dict(stage='transfer')
    check.accept(report,path,lambda:pytest.fail('rejected path continued'),4.5)
    assert check.finished and calls[0][0] is False
    assert report['quality_path_witness']==dict(joint_names=loaded.ARM,positions=rows)

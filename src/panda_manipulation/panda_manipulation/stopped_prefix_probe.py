"""Admission-only diagnostic for a stopped center carry. No action client or execution role."""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from math import dist,isfinite

from .carry_prefix_admission import IDENTITY_KEYS,JOINTS,LIMITS,match,scene_geometry
from .carry_time_law import trajectory_inputs
from .first_pass_reference import unpacked
from .shared_arm_timing import trajectory_digest
from .grasp_standoff import PAD_CASE_ID

POLICY='center_stopped_prefix_admission_only_v1'


def require(condition,message):
    if not condition:raise ValueError(message)


def load(path,expected):
    p=Path(path).resolve(strict=True)
    require('runs' in p.parts and p.name=='fixture.json' and p.stat().st_size<=2_000_000,'bounded local fixture required')
    raw=p.read_bytes();require(sha256(raw).hexdigest()==expected,'stopped prefix fixture hash differs')
    f=json.loads(raw);cmd=unpacked(f['command_cdr']);path,t=trajectory_inputs(cmd)
    require(f['policy']==POLICY and f['limits']==LIMITS and f['candidate_id']==PAD_CASE_ID
            and f['joint_names']==JOINTS and f['guard']['command_sha256']==trajectory_digest(cmd)==f['command_sha256']
            and f['guard']['duration_ns']==t[-1] and f['guard']['validated_samples']==2*len(t)-1
            and 0<f['cover_ns']<f['unchanged_ns']<t[-1]<=40_000_000_000
            and max(abs(a-b) for a,b in zip(path.points[0].positions,f['joint_positions'][:7],strict=True))<=LIMITS['arm_rad']
            and not any(path.points[-1].velocities) and not any(path.points[-1].accelerations),
            'stopped prefix fixture contract differs')
    return f


def seed_for(fixture,candidate):
    from .attachment_calibration import rotation_distance
    from .pick_plan_pipeline import PANDA_JOINT_LIMITS
    ref=fixture['pick_seed'];arm=ref['arm'];a,b=ref['pose'],candidate['grasp_pose']
    require(candidate['candidate_id']==fixture['candidate_id']==PAD_CASE_ID and a['frame_id']==b['frame_id']=='panda_link0'
            and dist([a['position'][k] for k in 'xyz'],[b['position'][k] for k in 'xyz'])<=.002
            and rotation_distance(a,b)<=.01 and len(arm)==7 and all(isfinite(q) and
                PANDA_JOINT_LIMITS[n][0]<=q<=PANDA_JOINT_LIMITS[n][1] for n,q in zip(JOINTS[:7],arm,strict=True)),
            'diagnostic IK seed outside candidate/model envelope')
    return list(arm)


def connection_for(fixture,candidate,goal):
    seed_for(fixture,candidate)
    from .pick_plan_pipeline import PANDA_JOINT_LIMITS
    q=fixture['connection_endpoint']['arm'];old=fixture['connection_endpoint']['original_goal'];tol=1e-5
    require(len(q)==len(goal)==len(old)==7 and all(isfinite(a) and isfinite(b) and isfinite(c)
            and PANDA_JOINT_LIMITS[n][0]<=a-tol<=a+tol<=PANDA_JOINT_LIMITS[n][1]
            and abs(a-b)+tol<=.002 and abs(a-c)+tol<=.002 for n,a,b,c in zip(JOINTS[:7],q,goal,old,strict=True)),
            'historical connection endpoint is not inside both original goal intervals')
    return list(q),tol


def probe(operation,fixture):
    from moveit_msgs.msg import PlanningSceneComponents,Constraints
    from moveit_msgs.srv import GetPlanningScene
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.set_message import set_message_fields
    from .private_loaded_reverse import verify_anchor
    from .execution_scene_readback import snapshot_errors
    from .payload_contact_session import scene_snapshot
    from .transfer_spline_projection import verify_async
    node=operation.node
    rec=dict(policy=POLICY,fixture_sha256=node.stopped_prefix_sha256,checks=[],scenes=[],command_sha256=fixture['command_sha256'],
             admitted=False,controller_requested=False,reason=None)
    operation.audit['stopped_prefix_probe']=rec
    def finish(reason,passed=False):
        if not node.active:return
        rec.update(admitted=passed,reason=str(reason));node.finish_failed('stopped prefix admission only: '+str(reason))
    errors=(RuntimeError,ValueError,KeyError,AttributeError,TypeError,IndexError)
    def state():
        node.computation_budget.check()
        require(node.private_loaded_execution is operation and node.center_pad_case=='centered' and
                operation.audit['pre_transfer_attachment_check']['passed'],'changed stopped-prefix owner')
        anchor=verify_anchor(node,operation.anchor)
        identity={k:node.start_scene_admission[k] for k in IDENTITY_KEYS}
        identifier=node.candidate['candidate_id']
        grade=match(fixture,anchor,identity,identifier)
        rec['checks'].append(dict(anchor=deepcopy(anchor),identity=identity,candidate_id=identifier,metrics=grade))
        require(grade['passed'],'; '.join(grade['errors']))
        return anchor
    def check_scene(reply):
        anchor=state();actual=scene_geometry(message_to_ordereddict(reply.scene))
        require(actual==fixture['scene_geometry_sha256'] and not snapshot_errors(anchor['source_expected'],scene_snapshot(reply.scene)),
                'live static geometry or held ownership differs')
        rec['scenes'].append(actual)
        return anchor
    try:
        state()
        full=GetPlanningScene.Request(components=PlanningSceneComponents(components=1023))
        constraints=Constraints();set_message_fields(constraints,deepcopy(fixture['constraints']))
        cmd=unpacked(fixture['command_cdr'])
    except errors as exc:finish(exc);return
    def first(reply):
        if not node.active:return
        try:anchor=check_scene(reply)
        except errors as exc:finish(exc);return
        def guarded(proof):
            try:
                state()
                require(proof['command_sha256']==fixture['command_sha256'],'live spline digest differs')
                rec['guard']=proof
            except errors as exc:finish(exc);return
            def last(reply):
                try:check_scene(reply)
                except errors as exc:finish(exc);return
                finish('matched start and live spline verified; no carry sent',True)
            node.call_place_precheck_service(node.precheck_scene_client,full,last,finish,timeout_s=2.)
        verify_async(node,cmd,constraints,anchor['source_expected'],guarded,finish)
    node.call_place_precheck_service(node.precheck_scene_client,full,first,finish,timeout_s=2.)


def readback(task,fixture,expected):
    require(task.get('stopped_prefix_sha256')==expected and task['final_state']=='FAILED','admission probe cannot be a pick success')
    require(not any(e['controller_commanded'] for e in task['arm_timing_events'] if e['phase']=='ATTACHED_TRANSFER') and
            not any(e['stage']=='ompl_to_pre_place' for e in task['arm_action_deadline_events']),'probe sent a carry')
    rec=(task.get('calibrated_suffix_audit') or {}).get('stopped_prefix_probe')
    uses=[(audit,attempt) for audit in task.get('open_reverse_branch_audits',[]) for attempt in audit['attempts']
          if 'stopped_prefix_seed_sha256' in attempt]
    if (task.get('stopped_prefix_seeded') and rec is not None) or uses:
        audit,attempt=uses[0] if len(uses)==1 else (None,None)
        require(audit is not None and task.get('stopped_prefix_seeded') is True and
                attempt['stopped_prefix_seed_sha256']==expected and attempt['seed_index']==0,'IK seed use differs')
        ik=task['private_prediction_events'][attempt['ik']['private_prediction_sequence']-1]
        js=ik['request']['start_state']['joint_state'];q=dict(zip(js['name'],js['position'],strict=True))
        require(ik['executed'] is False and ik['mode']==0 and ik['phase']=='READY_WORLD'
                and [q[n] for n in JOINTS[:7]]==seed_for(fixture,audit['candidate']) and
                all(q[n]==.035 for n in JOINTS[-2:]),'not a live planned-open IK initial guess')
        if task.get('stopped_prefix_tight_connection') and (rec is not None or 'private_prediction_sequence' in attempt['connection']):
            seq=attempt['connection']['private_prediction_sequence']
            conn=task['private_prediction_events'][seq-1]
            actual,=conn['request']['motion_plan_request']['goal_constraints']
            q,tol=connection_for(fixture,audit['candidate'],attempt['reverse']['joint_positions'][-1])
            require(conn['sequence']==seq and not conn['executed'] and conn['mode']==2 and
                    [j['joint_name'] for j in actual['joint_constraints']]==JOINTS[:7] and
                    all(j['position']==a and j['tolerance_above']==j['tolerance_below']==tol
                        for j,a in zip(actual['joint_constraints'],q,strict=True)),'connection subset did not replay')
    if rec is None:return dict(reached=False,admitted=False,reason=task['failure_reason'])
    require(rec['fixture_sha256']==expected and rec['policy']==POLICY and rec['controller_requested'] is False
            and rec['command_sha256']==fixture['command_sha256'] and rec['reason']
            and task['failure_reason']=='stopped prefix admission only: '+rec['reason'],'admission terminal not bound')
    for row in rec['checks']:
        require(row['metrics']==match(fixture,row['anchor'],row['identity'],row['candidate_id']),'fixture checks differ')
    if rec['admitted']:
        from .command_clearance import metric_errors
        from .loaded_transfer_duration import rejection_reasons
        from .private_loaded_reverse import attachment_check
        p=task['calibrated_suffix_audit']['pre_transfer_attachment_check']
        require(p==attachment_check(p['observation'],p['nominal_object_pose'],p['original_reference'],p['owned_model'])
                and p['passed'],'attachment proof changed')
        first=unpacked(fixture['command_cdr']).joint_trajectory.points[0]
        require(all(max(abs(a-b) for a,b in zip(first.positions,row['anchor']['feedback']['positions'][:7],strict=True))
                    <=LIMITS['arm_rad'] for row in rec['checks']),'measured joints differ from command start')
        proof=rec['guard']
        require(len(rec['checks'])==4 and all(r['metrics']['passed'] for r in rec['checks'])
                and rec['scenes']==[fixture['scene_geometry_sha256']]*2 and
                proof['command_sha256']==fixture['command_sha256'] and proof['validated_samples']==fixture['guard']['validated_samples']
                and proof['duration_ns']==fixture['guard']['duration_ns'] and proof['retimed'] is False
                and proof['sampled_scene_only'] is True and not metric_errors(proof['clearance'],proof['validated_samples'])
                and not rejection_reasons(proof['duration_ns'],proof['clearance']['minimum_world_clearance_m']),
                'incomplete live admission')
    return dict(reached=True,admitted=rec['admitted'],reason=rec['reason'],checks=[r['metrics'] for r in rec['checks']])

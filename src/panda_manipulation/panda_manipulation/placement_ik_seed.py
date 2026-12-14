"""Same-task nominal IK hints; never an execution state or trajectory cache."""
from copy import deepcopy
from math import dist,isfinite

POLICY='same_task_nominal_place_ik_seed_v1'
PRE_PLACE_POLICY='same_task_nominal_pre_place_ik_seed_v1'
ARM=[f'panda_joint{i}' for i in range(1,8)]
POSITION_LIMIT_M=.01
ROTATION_LIMIT_RAD=.05


class OutsideReuseEnvelope(ValueError):
    """A valid nominal hint is unsuitable for these calibrated goals."""

    def __init__(self,evidence):
        super().__init__('calibrated placement goal outside seed envelope')
        self.evidence=evidence


def goal_deltas(nominal,calibrated):
    from .attachment_calibration import rotation_distance
    from .execution_scene_readback import _pose
    if any(goal['frame_id']!='panda_link0' for goal in (nominal,calibrated)):
        raise ValueError('nominal seed goals must use the Panda base frame')
    old,new=(_pose(goal) for goal in (nominal,calibrated))
    translation=dist(tuple(old.position.as_dict().values()),tuple(new.position.as_dict().values()))
    if not isfinite(translation):raise ValueError('nominal seed goal delta is nonfinite')
    return dict(translation_m=translation,rotation_rad=rotation_distance(nominal,calibrated))


def select(rows,probes,events,candidate_id,place,pre_place,*,pre_place_first_enabled=False):
    matches=[row for row in rows if row.get('candidate_id')==candidate_id and row.get('loaded_path_valid') is True]
    if len(matches)!=1:raise ValueError('nominal place seed requires one selected whole-suffix result')
    reports=[r for r in matches[0]['loaded_path_checks'] if r['stage']=='private_reverse_place_branch' and r['success'] is True]
    if len(reports)!=1:raise ValueError('nominal place seed lacks a unique accepted branch')
    report=reports[0];index=report['probe_audit_index']
    if type(index) is not int or not 0<=index<len(probes):raise ValueError('nominal probe index invalid')
    probe=probes[index];seed=report['selected_seed_index']
    if (probe['scope']!='nominal_precheck' or probe['completed'] is not True or probe['candidate_id']!=candidate_id
            or probe['reports']!=report['seed_checks'] or type(seed) is not int or not 0<=seed<3):
        raise ValueError('nominal place seed source differs')
    attempt=next((a for a in report['attempts'] if a['seed_index']==seed and a['success'] is True),None)
    if (attempt is None or not attempt['checks'] or attempt['checks'][0]['stage']!='transfer'
            or attempt['checks'][-1]['stage']!='home' or not all(c['success'] is True for c in attempt['checks'])):
        raise ValueError('nominal place seed lacks complete forward suffix')
    deltas=dict(place=goal_deltas(probe['place'],place),pre_place=goal_deltas(probe['pre_place'],pre_place))
    branch=probe['reports'][seed]
    if branch['seed_index']!=seed or branch['reverse_valid'] is not True:raise ValueError('nominal reverse branch rejected')
    from .private_loaded_reverse import preview_route
    ik_key,preview_key,_=preview_route(pre_place_first_enabled,probe,branch)
    for name,mode in (('ik',0),('reverse',1)):
        sequence=branch[name]['private_prediction_sequence']
        if type(sequence) is not int or not 1<=sequence<=len(events):raise ValueError('nominal private sequence invalid')
        event=events[sequence-1];request=event['request']
        target=probe[ik_key if name=='ik' else preview_key]
        if (event['sequence']!=sequence or event['mode']!=mode or request['mode']!=mode
                or event['phase']!=request['phase'] or event['phase']!='ATTACHED_DESCENT'
                or event['source_phase']!=request['source_phase'] or event['source_phase']!='APPROACH_WORLD'
                or event['executed'] is not False or event['errors'] or event['source_validation_errors']
                or event['diagnostic_validation_errors'] or event['goal_clearance_validation_errors']
                or event['source_acquisition_report']['valid'] is not True
                or request['header']['frame_id']!=target['frame_id']
                or request['waypoints']!=[dict(position=target['position'],orientation=target['orientation'])]):
            raise ValueError('nominal private reply not accepted')
        if mode==1 and (event['fraction']!=1. or branch['reverse']['fraction']!=1.):
            raise ValueError('nominal reverse path incomplete')
    reverse=events[branch['reverse']['private_prediction_sequence']-1]['request']
    joints=reverse['start_state']['joint_state'];values=dict(zip(joints['name'],joints['position']))
    if len(joints['name'])!=9 or len(values)!=9 or len(joints['position'])!=9:
        raise ValueError('nominal IK endpoint incomplete')
    if any(values[name]!=.024 for name in ('panda_finger_joint1','panda_finger_joint2')):
        raise ValueError('nominal IK endpoint hand differs')
    positions=[values[name] for name in ARM]
    from .pick_plan_pipeline import normalized_joint_limit_margin
    if any(type(v) not in (int,float) or not isfinite(v) for v in positions) or normalized_joint_limit_margin(ARM,positions)<=0:
        raise ValueError('nominal IK endpoint nonfinite or outside joint bounds')
    provenance=dict(policy=PRE_PLACE_POLICY if ik_key=='pre_place' else POLICY,candidate_id=candidate_id,
        probe_audit_index=index,nominal_seed_index=seed,ik_sequence=branch['ik']['private_prediction_sequence'],
        reverse_sequence=branch['reverse']['private_prediction_sequence'])
    if any(v['translation_m']>POSITION_LIMIT_M or v['rotation_rad']>ROTATION_LIMIT_RAD for v in deltas.values()):
        raise OutsideReuseEnvelope(dict(**provenance,reason='outside_reuse_envelope',deltas=deltas,
            translation_limit_m=POSITION_LIMIT_M,rotation_limit_rad=ROTATION_LIMIT_RAD,
            original_seed_index=1,nominal_coordinates_reused=False,trajectory_reused=False))
    return dict(**provenance,
        joint_names=ARM[:],positions=positions,nominal_place=deepcopy(probe['place']),calibrated_place=deepcopy(place),
        replaces_seed_index=1,trajectory_reused=False,measured_fingers_replaced=False)


def from_node(node,candidate_id,place,pre_place):
    return select(node.grasp_candidate_prevalidation_results,node.loaded_reverse_probe_audits,
        node.private_prediction_events,candidate_id,place,pre_place,
        pre_place_first_enabled=getattr(node,'use_pre_place_first_ik_seed',False))


def readback_errors(task):
    try:
        enabled=task.get('use_nominal_placement_ik_seed',False)
        if type(enabled) is not bool:raise ValueError('nominal placement seed flag differs')
        if enabled and task.get('loaded_reverse_branch_policy')!='private_loaded_reverse_seed_v1':
            raise ValueError('nominal seed lacks explicit private loaded policy')
        for probe in task.get('loaded_reverse_probe_audits',[]):
            hint=probe.get('nominal_ik_seed_hint')
            refusal=probe.get('nominal_ik_seed_refusal')
            if not enabled or probe['scope']!='measured_execution':
                if hint is not None or refusal is not None or any('ik_seed_origin' in r for r in probe['reports']):
                    raise ValueError('unrequested nominal seed activity')
                continue
            expected=None;expected_refusal=None
            try:
                expected=select(task['grasp_candidate_prevalidation_results'],task['loaded_reverse_probe_audits'],
                    task['private_prediction_events'],task['selected_grasp_candidate_id'],probe['place'],probe['pre_place'],
                    pre_place_first_enabled=task.get('use_pre_place_first_ik_seed',False))
            except OutsideReuseEnvelope as error:
                expected_refusal=error.evidence
            if hint!=expected or refusal!=expected_refusal:
                raise ValueError('nominal placement hint/refusal provenance differs')
            for row in probe['reports']:
                if row['seed_index']!=1:
                    if 'ik_seed_origin' in row:raise ValueError('nominal hint replaced another seed')
                    continue
                if expected is None:
                    if 'ik_seed_origin' in row:raise ValueError('refused hint was used')
                    from .private_loaded_reverse import original_home_offset_seed
                    positions=original_home_offset_seed(1)
                else:
                    if row.get('ik_seed_origin')!=expected['policy']:raise ValueError('nominal hint not recorded at seed one')
                    positions=expected['positions']
                query=task['private_prediction_events'][row['ik']['private_prediction_sequence']-1]['request']
                joints=query['start_state']['joint_state'];values=dict(zip(joints['name'],joints['position']))
                if [values[name] for name in ARM]!=positions:raise ValueError('private IK input differs from admitted seed')
        return []
    except (ValueError,KeyError,TypeError,IndexError,AttributeError,StopIteration,OverflowError) as error:
        return ['nominal placement IK seed evidence: '+str(error)]

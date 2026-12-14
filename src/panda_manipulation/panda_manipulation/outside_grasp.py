"""Opt-in negative-Y workcell proposals. IK is not collision or execution evidence."""
from copy import deepcopy
from hashlib import sha256
from math import cos, dist, isfinite, pi, sin, sqrt

from .geometry import PoseSpec, Quaternion, Vector3, pose_from_dict, relative_pose
from .grasp import GraspSequence
from .ik_consistency import ARM, source_position_domains
from .shared_grasp_candidates import POLICY as INPUT_POLICY, center_pose
from .shared_nominal_geometry import POLICY as INPUT_GEOMETRY

POLICY = 'outside_bisector_branches_v1'
CENTERED = 'outside_stock_axis_center_v1'
CLEAR_PALM = 'outside_stock_palm_clearance_v1'
PITCHED = 'outside_stock_pivot40_v1'


def upright_checkpoint(sample,now):
    from .gazebo_pick_validator import DEFAULT_MAXIMUM_TILT_DEG,upright_tilt_degrees
    if sample is None:raise ValueError('missing physical orientation receipt')
    stamp,q=sample
    if (not isfinite(now) or not isfinite(stamp) or not 0.<=now-stamp<=.15 or len(q)!=4 or
            not all(map(isfinite,q)) or abs(sum(x*x for x in q)-1.)>1e-4):
        raise ValueError('stale or invalid physical orientation receipt')
    angle=upright_tilt_degrees(q)
    return dict(accepted=angle<=DEFAULT_MAXIMUM_TILT_DEG,tilt_deg=angle,limit_deg=DEFAULT_MAXIMUM_TILT_DEG,
                receipt_monotonic_s=stamp,checked_monotonic_s=now,quaternion_xyzw=list(q),
                source='headerless Gazebo pose receipt; simulation veto only')


def upright_readback_errors(task):
    try:
        rows=task['outside_upright_checks']
        for i,row in enumerate(rows):
            if 'reason' not in row:
                expected=upright_checkpoint((row['receipt_monotonic_s'],row['quaternion_xyzw']),row['checked_monotonic_s'])
                if row!=dict(stage=row['stage'],**expected):raise ValueError('upright check cannot be replayed')
            elif row['accepted'] is not False:raise ValueError('missing measurement promoted')
            if not row['accepted'] and (i!=len(rows)-1 or task['final_state']!='FAILED' or
                    not task['failure_reason'].startswith('outside upright checkpoint '+row['stage']+':')):
                raise ValueError('rejected endpoint continued')
        if task['final_state']=='SUCCESS':
            stages=[r['stage'] for r in rows]
            required=[f'pre_place_transfer_stage_{n}_pose' for n in range(1,task['pre_place_transfer_stage_count']+1)]
            required += [f'place_descent_stage_{n}_pose' for n in range(1,task['place_descent_stage_count']+1)]
            if stages[:len(required)]!=required or stages[len(required):]!=['place_feedback']:
                raise ValueError('missing completed upright endpoint sequence')
        return []
    except (KeyError,TypeError,ValueError,AttributeError) as error:return ['outside upright readback: '+str(error)]


def geometry(contract,policy=POLICY):
    if contract['policy'] != INPUT_POLICY or contract['task_geometry_policy'] != INPUT_GEOMETRY:
        raise ValueError('outside proposals require a guarded upright source contract')
    target, place = (pose_from_dict(contract[k]) for k in ('target_center','place_center'))
    if any(p != center_pose(p) for p in (target,place)):
        raise ValueError('outside geometry requires upright base-frame centers')
    # Hand Z points down and towards -X. Approach is the bisector of world up and hand back.
    hand_q = Quaternion(cos(pi/8),0.,-sin(pi/8),0.)
    if policy not in (POLICY,CENTERED,CLEAR_PALM,PITCHED):raise ValueError('unsupported outside geometry')
    from .stock_pinch_support import support,palm_clearance
    shift=support()['shift_base_x_m'] if policy!=POLICY else 0.
    dz=palm_clearance()['shift_base_z_m'] if policy in (CLEAR_PALM,PITCHED) else 0.
    def hand(box):
        p=box.position
        if policy==PITCHED:
            from .outside_pitch import tilted_hand
            h=tilted_hand([p.x+.119/sqrt(2)+shift,p.y,p.z+.119/sqrt(2)+dz,hand_q.x,0.,hand_q.z,0.],[p.x,p.y,p.z])
            return PoseSpec(box.frame_id,Vector3(*map(float,h[:3])),Quaternion(*map(float,h[3:])))
        return PoseSpec(box.frame_id,Vector3(p.x+.119/sqrt(2)+shift,p.y,p.z+.119/sqrt(2)+dz),hand_q)
    pick, release = hand(target), hand(place)
    half=pi/9 if policy==PITCHED else pi/8
    return GraspSequence(policy,target,relative_pose(pick,target,'panda_hand'),
        pick.translated(.08*sin(half),0.,.08*cos(half)),pick,pick.translated(0.,0.,.12),
        release,release.translated(0.,0.,.12),1.).as_dict()


def release_branches(pose,lo,hi,midpoints):
    from panda_manipulation_cpp.endpoint_fk import propose_hand_branches
    rows=list(propose_hand_branches(pose,lo,hi))
    if midpoints:
        from panda_manipulation_cpp.endpoint_fk import propose_release_midpoints
        rows.extend(propose_release_midpoints(pose,lo,hi))
    return rows


def retry_release_seed(reason,index,count):
    if not (0<=index and index+1<count<=3):return False
    return (reason in ('transfer: outside connection: combined carry time or length exceeded',
                       'transfer: outside connection: IK branch discontinuity',
                       'transfer: outside segment below 5 mm clearance') or
            reason in {f'descent_{i}: outside segment below 5 mm clearance' for i in range(1,7)})


def branch_queue(contract, admission, xml,*,center_stock=False,clear_palm=False,release_midpoints=False,pitched=False,
                 contact_profile='stock'):
    from panda_manipulation_cpp.endpoint_fk import EndpointFk, propose_hand_branches
    if sha256(xml.encode()).hexdigest()!=admission['robot_description_sha256']:
        raise ValueError('outside branch model differs from admitted model')
    policy=CENTERED if center_stock else POLICY
    if release_midpoints and not clear_palm:raise ValueError('release midpoints require screened stock geometry')
    if clear_palm:
        from .stock_pinch_support import verify_palm,palm_clearance
        if not center_stock:raise ValueError('palm clearance requires the stock centered grasp')
        verify_palm(xml);policy=CLEAR_PALM
    if center_stock:
        from .stock_pinch_support import verify_mount,support
        verify_mount(xml,contact_profile=contact_profile)
    if pitched:
        if not (center_stock and clear_palm and release_midpoints):raise ValueError('stock pitch requires measured stock midpoint profile')
        policy=PITCHED
    base=geometry(contract,policy)
    boxes={b['id']:b for b in admission['expected_geometry']['boxes']}
    edge=min(contract[k]['position']['x'] for k in ('target_center','place_center'))
    if boxes['target_cube']['size']!=[.05,.05,.08] or any(
            boxes[k]['pose_xyz'][0]+boxes[k]['size'][0]/2>=edge
            for k in ('obstacle_block','static_auxiliary_obstacle')):
        raise ValueError('outside grasp requires open positive-X side at both endpoints')
    limits=source_position_domains(xml); fk=EndpointFk(xml)
    def solve(key):
        p=base[key]; pose=[p['position'][i] for i in 'xyz']+[p['orientation'][i] for i in 'xyzw']
        rows={}
        proposals=release_branches(pose,limits['lower_bounds'],limits['upper_bounds'],release_midpoints) if key=='place_pose' else (
            propose_hand_branches(pose,limits['lower_bounds'],limits['upper_bounds']))
        for r in proposals:
            residual=fk.residual(r.joints,pose)
            if not all(map(isfinite,residual)) or max(dist(residual[:3],[0.]*3),dist(residual[3:],[0.]*3))>1e-5:
                raise ValueError('outside candidate FK disagrees with the measured model')
            rows[r.wrist_index,r.branch]=list(r.joints)
        return rows
    pre,pick,release=(solve(k) for k in ('pre_grasp_pose','grasp_pose','place_pose'))
    measured=admission['joint_state']
    by_name=dict(zip(measured['names'],measured['positions'],strict=True))
    start=[by_name[n] for n in ARM]
    keys=sorted(pre.keys() & pick.keys(),key=lambda k:(dist(start,pre[k]),k))
    rows=[]
    for i,b in keys:
        releases=sorted(release,key=lambda k:(dist(pick[i,b],release[k]),k))
        if not releases:break
        c=deepcopy(base); c.update(candidate_id=f'{policy}_w{i}_b{b}',shared_grasp_policy=policy,
            grasp_pitch_offset_deg=40. if pitched else 45.,orientation_yaw_offset_deg=0.,outside_pregrasp_joints=pre[i,b],
            outside_release_seeds=[release[k] for k in releases[:3]])
        rows.append(c)
    receipt=dict(policy=policy,input_policy=INPUT_POLICY,robot_description_sha256=admission['robot_description_sha256'],
        world_sha256=admission['world_sha256'],source_stamp_ns=measured['stamp_ns'],
        candidate_ids=[c['candidate_id'] for c in rows],pregrasp_count=len(pre),grasp_count=len(pick),
        release_count=len(release),collision_checked=False)
    if center_stock:receipt['stock_support']=support().copy()
    if clear_palm:receipt['palm_clearance']=palm_clearance().copy()
    if release_midpoints:receipt['release_grid']='original_nine_plus_eight_midpoints_top_three_v1'
    return rows,receipt


def validate_place(candidate,contract,calibration_event=None):
    policy=candidate['shared_grasp_policy']
    expected=geometry(contract,policy)
    if calibration_event is not None:
        from .attachment_calibration import FULL_POSE_POLICY,event_errors
        value=calibration_event['calibration']
        if (event_errors(calibration_event) or value['policy']!=FULL_POSE_POLICY or
                value['nominal_object_pose']!=expected['object_pose'] or
                value['nominal_object_in_hand_pose']!=expected['object_in_hand_pose']):
            raise ValueError('outside placement calibration does not bind the selected nominal grasp')
        expected['object_in_hand_pose']=value['measured_object_in_hand_pose']
    if (candidate['candidate_id'] not in {f'{policy}_w{i}_b{b}' for i in range(9) for b in range(4)} or
            any(candidate[k]!=expected[k] for k in ('place_pose','object_pose','object_in_hand_pose','grasp_pose'))):
        raise ValueError('outside candidate/placement contract differs')

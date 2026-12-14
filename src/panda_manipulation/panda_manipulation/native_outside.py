"""Independent installed-model replay of native outside IK proposals, not a task verdict."""
from hashlib import sha256
from math import cos,dist,isfinite,pi,sin,sqrt
from .admission_model import installed_descriptions
from .finger_contact_geometry import task_contact_profile
from .ik_consistency import source_position_domains
from .outside_grasp import CENTERED,CLEAR_PALM,PITCHED,upright_checkpoint
from .shared_grasp_candidates import native_parameters
from .stock_pinch_support import support,verify_mount


def check(record,xml):
    from panda_manipulation_cpp.endpoint_fk import EndpointFk,propose_hand_branches
    expected=native_parameters();values=record['shared_grasp_pose_values']
    if (record.get('native_center_stock_pinch') is not True or record.get('grasp_candidate_policy')!='shared_palm_v1'
            or record['shared_grasp_ids']!=expected['shared_grasp_ids'] or len(values)!=168 or
            any(not isfinite(a) or abs(a-b)>1e-8 for a,b in zip(values,expected['shared_grasp_pose_values'],strict=True))
            or sha256(xml.encode()).hexdigest()!=record['start_scene_admission']['robot_description_sha256']):
        raise ValueError('native outside source binding differs')
    profile=task_contact_profile(record)
    verify_mount(xml,contact_profile=profile);limits=source_position_domains(xml);fk=EndpointFk(xml)
    p=record['controlled_target_snapshot']['body']['selected_pose']['position']
    pick=[p['x']+.119/sqrt(2)+support()['shift_base_x_m'],p['y'],p['z']+.119/sqrt(2)]
    raised=record.get('native_model_palm_clearance',False)
    if raised:
        from .stock_pinch_support import verify_palm,palm_clearance
        verify_palm(xml);pick[2]+=palm_clearance()['shift_base_z_m']
    policy=CLEAR_PALM if raised else CENTERED
    quat=[cos(pi/8),0.,-sin(pi/8),0.]
    half=pi/8
    if record.get('stock_pitch_compensation'):
        if not raised or not record.get('native_release_midpoints'):raise ValueError('stock pitch missing parent profile')
        from .outside_pitch import tilted_hand
        hand=tilted_hand([*pick,*quat],[p['x'],p['y'],p['z']])
        pick,quat=hand[:3].tolist(),hand[3:].tolist();half=pi/9;policy=PITCHED
    viable={False:set(),True:set()};cache={}
    for row in record['native_outside_branches']:
        hand=row['hand'];joints=row['joints'];release=row['release']
        if not release and (dist(hand[:3],pick)>1e-7 or min(dist(hand[3:],q) for q in (quat,[-v for v in quat]))>1e-7):
            raise ValueError('native pick not derived from the bound RGB-D center and stock support')
        if tuple(hand) not in cache:
            cache[tuple(hand)]={(b.wrist_index,b.branch):b.joints for b in
                propose_hand_branches(hand,limits['lower_bounds'],limits['upper_bounds'])}
        if row['wrist']>=9:
            if not (raised and release and record.get('native_release_midpoints') is True):
                raise ValueError('unexpected midpoint outside screened release')
            from panda_manipulation_cpp.endpoint_fk import propose_release_midpoints
            if (row['wrist'],row['branch']) not in cache[tuple(hand)]:
                cache[tuple(hand)].update({(b.wrist_index,b.branch):b.joints for b in
                    propose_release_midpoints(hand,limits['lower_bounds'],limits['upper_bounds'])})
        key=(row['wrist'],row['branch'])
        if (type(release)!=bool or type(row['clear'])!=bool or len(joints)!=7 or not all(map(isfinite,joints)) or
                dist(cache[tuple(hand)][key],joints)>1e-8):
            raise ValueError('native IK slot differs from installed model')
        res=fk.residual(joints,hand)
        if any(not isfinite(v) or abs(v)>1e-5 for v in (*res,row['position_error_m'],row['angle_error_rad'])):
            raise ValueError('native IK FK residual differs')
        if 'pregrasp_matched' in row:
            pre=[hand[0]+.08*sin(half),hand[1],hand[2]+.08*cos(half),*hand[3:]]
            if not release and tuple(pre) not in cache:
                cache[tuple(pre)]={(b.wrist_index,b.branch):b.joints for b in
                    propose_hand_branches(pre,limits['lower_bounds'],limits['upper_bounds'])}
            if row['pregrasp_matched'] is not (release or key in cache[tuple(pre)]):raise ValueError('native pregrasp intersection differs')
        if row.get('nominal_open_check') and (not raised or not release or row['clear'] and not row['open_gap_m']>=.005):
            raise ValueError('native open clearance evidence differs')
        if row.get('calibrated_loaded_check') and (not release or not record.get('native_release_midpoints')
                or row.get('nominal_open_check') or not isfinite(row['loaded_gap_m'])
                or row['clear'] and row['loaded_gap_m']<.005):
            raise ValueError('native calibrated loaded release clearance differs')
        if row['clear'] and row.get('pregrasp_matched',True):viable[release].add(f'{policy}_w{key[0]}_b{key[1]}')
    if record['final_state']=='SUCCESS':
        if record.get('native_calibrated_floor_screen') and not any(
                r.get('calibrated_loaded_check') and r['clear'] and r['loaded_gap_m']>=.005
                and f"{policy}_w{r['wrist']}_b{r['branch']}"==record['native_outside_release_id']
                for r in record['native_outside_branches']):
            raise ValueError('selected calibrated release endpoint lacks loaded clearance')
        if raised and not any(r.get('nominal_open_check') and r['clear'] and
                f"{policy}_w{r['wrist']}_b{r['branch']}"==record['native_outside_nominal_release_id']
                for r in record['native_outside_branches']):
            raise ValueError('native nominal opened endpoint was not checked')
        if (record['shared_grasp_endpoint_verified'] is not True or record['shared_grasp_selected_id'] not in viable[False]
                or record['native_outside_release_id'] not in viable[True]):raise ValueError('unbound selected branch')
        rows=record['native_outside_upright']
        if [r['stage'] for r in rows]!=['move to place','lower object','release gripper']:
            raise ValueError('native upright physical checkpoints missing')
        for r in rows:
            v=upright_checkpoint((r['received'],r['quaternion']),r['checked'])
            if not v['accepted'] or abs(v['tilt_deg']-r['tilt_deg'])>1e-5:raise ValueError('native tilt differs')
        audits=[a for a in record['nominal_geometry_audits'] if a['stage']=='approach object']
        if len(audits)!=2 or any(dist(a['axis_world'],[-sin(half),0.,-cos(half)])>1e-6 for a in audits):
            raise ValueError('native approach did not follow the registered bisector')
    return viable


def readback_errors(record):
    try:
        check(record,installed_descriptions(task_contact_profile(record))[0]);return []
    except (ValueError,TypeError,KeyError,IndexError,RuntimeError) as exc:
        return ['native outside: '+str(exc)]

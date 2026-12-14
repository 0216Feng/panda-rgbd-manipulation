"""Read-only motion evidence for the first controller-accepted loaded transfer."""
from hashlib import sha256
from math import degrees, dist
from pathlib import Path

from .attachment_calibration import event_errors, rotation_distance
from .finger_hold_witness import controller, nearest
from .geometry import pose_from_dict, relative_pose
from .lift_load_witness import CARRY_CHANNELS, CARRY_SCHEMA, SPEC as LIFT, align, decode, require

STEP='cartesian_pre_place_transfer_stage_1_of_4'
SPEC=dict(LIFT,schema=CARRY_SCHEMA,channels=CARRY_CHANNELS,stage=STEP,
          max_controller_offset_ns=4_000_000,peak_context_ns=66_000_000)


def first_excursion(rows):
    return next((r for r in rows if r['relative_deg']>SPEC['threshold_deg'] or r['relative_translation_m']>.002),None)


def contact_context(contacts, at, radius):
    rows=[r for r in contacts if abs(r['stamp_ns']-at)<=radius]
    full=(len(rows)>=2 and rows[0]['stamp_ns']<=at-radius+2_000_000
          and rows[-1]['stamp_ns']>=at+radius-2_000_000
          and all(b['seq']==a['seq']+1 and 0<b['stamp_ns']-a['stamp_ns']<=2_000_000 for a,b in zip(rows,rows[1:])))
    foreign=[r['stamp_ns'] for r in rows if r['force']['foreign']]
    unilateral=[r['stamp_ns'] for r in rows if not r['force']['bilateral']]
    return dict(samples=len(rows),contiguous_source_coverage=full,foreign_samples=len(foreign),
                non_bilateral_samples=len(unilateral),first_foreign_ns=foreign[0] if foreign else None,
                first_non_bilateral_ns=unilateral[0] if unilateral else None)


def replay(path,task,world,*,quarantine_same_stamp=False):
    from .admission_model import installed_descriptions, model_hashes, verify_model, verify_fk
    from panda_manipulation_cpp.endpoint_fk import EndpointFk

    path=Path(path)
    (joints,contacts,poses,journal,jtc),foot=decode(path,controller=controller,carry=True,
                                                quarantine_same_stamp=quarantine_same_stamp)
    arm,=[a for a in task['arm_action_deadline_events'] if a['stage']==STEP]
    markers=[r for r in journal if r['marker'].get('step')==STEP and r['marker'].get('mode') in ('executing','executed')]
    require(found_action(arm,markers,foot,task),'first carry trace does not bind the acknowledged controller action')
    urdf,srdf=installed_descriptions(task['finger_contact_profile']);admission=task['start_scene_admission']
    verify_model(admission,model_hashes(urdf,srdf,world));fk=EndpointFk(urdf);verify_fk(admission,urdf,fk)
    event,=[e for e in task['payload_contact_events'] if 'calibration' in e]
    require(not event_errors(event),'invalid original grasp calibration')
    original=event['calibration']['observation'];hand,base=original['fk_sampling']['response_poses']
    ref=relative_pose(pose_from_dict(hand),pose_from_dict(original['sample']['pose']),'panda_hand')
    start,end=[r['ros_receipt_ns'] for r in markers]
    source=[r for r in poses if start<=r['stamp_ns']<=end]
    ambiguous=foot['quarantined_same_stamp']
    joint_excluded={r['stamp_ns'] for r in ambiguous if r['channel']==0}
    controller_excluded={r['stamp_ns'] for r in ambiguous if r['channel']==4}
    rows=align(joints,contacts,source,fk,pose_from_dict(base),ref.as_dict(),excluded_joint_stamps=joint_excluded)
    require(source and len(rows)>=len(source)*SPEC['minimum_pair_fraction'],'carry source-time alignment coverage too low')
    jtc_stamps=[r['stamp_ns'] for r in jtc]
    for row in rows:
        local=relative_pose(pose_from_dict(row['hand_world']),pose_from_dict(row['object_world']),'panda_hand')
        row['relative_translation_m']=dist(local.position.as_dict().values(),ref.position.as_dict().values())
        row['hand_delta_deg']=degrees(rotation_distance(row['hand_world'],hand))
        row['controller']=None if any(abs(s-row['stamp_ns'])<=SPEC['max_controller_offset_ns'] for s in controller_excluded) else nearest(
            jtc,jtc_stamps,row['stamp_ns'],SPEC['max_controller_offset_ns'])
    crossing=first_excursion(rows);peak=max(rows,key=lambda r:r['relative_deg'])
    return dict(trace_sha256=sha256(path.read_bytes()).hexdigest(),paired=len(rows),eligible=len(source),
                action_id=arm['goal_uuid'],earliest_excursion=crossing,peak=peak,
                peak_contact_context=contact_context(contacts,peak['stamp_ns'],SPEC['peak_context_ns']),
                first_contact_context=contact_context(contacts,crossing['stamp_ns'],SPEC['peak_context_ns']) if crossing else None,
                native_missing_sequences=[sum(b['seq']-a['seq']-1 for a,b in zip(rr,rr[1:]))
                                          for rr in (joints,contacts,poses,journal,jtc)],
                quarantined_same_stamp=ambiguous,strict_original_record=not quarantine_same_stamp,
                bounded_source_join=True,force_frame_assumed=False,causal_claim=False,formal_slots=0),rows


def found_action(arm,markers,foot,task):
    return (len(markers)==2 and [m['marker']['mode'] for m in markers]==['executing','executed']
            and [m['wall_ns'] for m in markers]==[foot['trigger_ns'],foot['end_ns']]
            and arm['transport_attempted'] and arm['outcome']=='SUCCESS' and len(arm['goal_uuid'])==16
            and abs(markers[0]['wall_ns']/1e9-arm['sent_monotonic_s'])<=.15
            and abs(markers[1]['wall_ns']/1e9-arm['completed_monotonic_s'])<=.15
            and foot['terminal_state']==task['final_state'])

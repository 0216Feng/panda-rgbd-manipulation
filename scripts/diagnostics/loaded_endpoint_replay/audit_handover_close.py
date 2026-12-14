"""Regrade a same-frame handover closure or motion interlock, without lift."""
import argparse
from math import dist
from pathlib import Path

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message

from audit_estimator_handover import audit as audit_handover
from audit_gazebo_closure import audit as audit_contact
from audit_live_closure import audit as audit_geometry
from audit_overhead_reference import digest, read
from check_measured_contact import measured_arm
from check_standoff import arm, object_pose
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import identity


def audit(run,source,*,with_full_chain=False):
    proof = audit_handover(run,source,with_closure=True,with_full_chain=with_full_chain)
    plan = read(run/'plan.json')
    if (not plan.get('observe_live_closure') or not plan.get('prepared_closure_checker')
            or not plan.get('live_corrected_approach') or not plan.get('live_world_y_plan_sha256')
            or read(run/'pitch_candidate.json')['world_y_offset_mm']!=-6.
            or not with_full_chain and any((run/f'gazebo_{phase}_goal.json').exists()
                for phase in ('lift','transfer','release'))):
        raise ValueError('expected the bounded centered closure-only diagnostic')
    trace = read(run/'live_reference_lease.json')
    event = next((e for e in trace['events'] if e['state']=='CANDIDATE'),None)
    geometry = None
    if event:
        geometry = audit_geometry(run,verified_approach=dict(online_summary=proof['summary'],
            closure_authorized=False,physical_grasp=False))
        if geometry['status']!='check_refused':
            refused = event['estimator_refusal']
            expected = dict(stamps_ns=event['stamps_ns'],refusal_sha256=identity(refused),
                            candidate_event_sha256=identity(event))
            if geometry['estimator_binding']!=expected:
                raise ValueError('closure used a different estimator-refusal witness')
            folder = run/'live_closure'
            req = deserialize_message((folder/'0.cdr').read_bytes(),Query.Request)
            settled = read(run/'result.json')['execution']['approach']['final']['positions']
            captured = read(run/'candidate_joint_feedback.json')['feedback']
            if (req.phase!='ATTACHED_DESCENT' or req.source_phase!='READY_WORLD'
                    or arm(req).tolist()!=measured_arm(captured,event,settled)
                    or dist(object_pose(req).position.as_dict().values(),event['candidate_m'])>1e-8):
                raise ValueError('closure sweep differs from stopped joints or candidate geometry')
    hand = audit_contact(run) if plan.get('gazebo_close_probe') else None
    if hand and hand['contact_verified'] and (
            not geometry or geometry['status']!='geometry_verified'
            or hand['hand_goals'] not in ((1,2,3) if with_full_chain else (1,))):
        raise ValueError('measured contact bypassed geometry or squeeze inventory')
    if plan.get('closure_interlock_shift') and (run/'gazebo_close_goal.json').exists():
        raise ValueError('moving target bypassed the closure interlock')
    return dict(policy='estimator_bound_closure_v1',handover=proof,geometry=geometry,contact=hand,
        moving_target_refused=bool(geometry and geometry['status']=='physical_target_moved'),
        measured_bilateral_contact=bool(hand and hand['contact_verified']),
        closure_receipt_sha256=digest(run/'live_closure_result.json') if
            (run/'live_closure_result.json').exists() else None,
        lift_verified=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','source','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run,args.source)
    atomic(args.output,report)
    print(report['measured_bilateral_contact'],report['moving_target_refused'],
          report['geometry']['status'] if report['geometry'] else None)

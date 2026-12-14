#!/usr/bin/env python3
"""Replay one fixed-scene loaded-angle refusal and locate it relative to the measured lift."""
import argparse
import csv
from hashlib import sha256
import json
from math import degrees
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.geometry import pose_from_dict,relative_pose
from panda_manipulation.held_state_window import MAX_ATTACHMENT_ROTATION_RAD,MAX_ATTACHMENT_TRANSLATION_M
from panda_manipulation.late_held_diagnostic import DRIFT,replay_evidence
from panda_manipulation.payload_rotation import rotation_distance_degrees,rotation_file_errors
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.start_scene_admission import paired_admission_errors


def orientation(pose):
    return [pose['orientation'][axis] for axis in 'xyzw']


def timeline(rows,reference,begin,end,limit_degrees):
    selected=[]
    for row in rows:
        if row['rotation_status']!='valid' or row['rotation_pose_receipt_steady_ns']=='':
            continue
        t=int(row['rotation_pose_receipt_steady_ns'])*1e-9
        if begin<=t<=end:
            q=[float(row['rotation_object_in_hand_q'+axis]) for axis in 'xyzw']
            selected.append(dict(receipt_monotonic_s=t,rotation_deg=rotation_distance_degrees(reference,q),
                object_z_m=float(row['rotation_object_z']),reported_stage=row['stage'],
                bilateral=(row['rotation_left_contact']==row['rotation_right_contact']=='True')))
    if not selected or any(a['receipt_monotonic_s']>b['receipt_monotonic_s'] for a,b in zip(selected,selected[1:])):
        raise ValueError('missing or out-of-order valid lift telemetry')
    return selected,next((row for row in selected if row['rotation_deg']>limit_degrees),None)


def replay(directory, native_path=None):
    target=directory/'result.json'
    raw=target.read_bytes()
    capture=json.loads(raw)
    config=json.loads((directory/'experiment_config.json').read_text())
    task=capture['pipeline_result']
    stage='cartesian_pre_place_transfer_stage_1_of_4'
    stop,=[e for e in task['arm_timing_events'] if e['step']==stage]
    row=stop['late_held_dispatch']
    arm,=[a for a in task['arm_action_deadline_events'] if a['stage']=='cartesian_lift']
    if (config['regression_scene']['family']!='fixed' or task['final_state']!='FAILED'
            or task['failure_reason']!='late held dispatch refused: '+DRIFT
            or row['status']!='REFUSED' or row['reason']!=DRIFT or row['commands']!=0
            or stop['controller_commanded'] is not False
            or any(a['stage']==stage and a['transport_attempted'] for a in task['arm_action_deadline_events'])
            or arm['outcome']!='SUCCESS' or arm['transport_attempted'] is not True):
        raise ValueError('expected a fixed task with a completed lift and no first transfer dispatch')
    replay_evidence(row,task)
    source,=[event['calibration'] for event in task['payload_contact_events']
             if event['sequence']==row['calibration_sequence']]
    sample=source['observation']['sample']
    hand=source['observation']['fk_sampling']['response_poses'][0]
    ref=relative_pose(pose_from_dict(hand),pose_from_dict(sample['pose']),'panda_hand').as_dict()
    started=arm['sent_monotonic_s']
    ended=arm['completed_monotonic_s']
    guard=row['ended_ns']*1e-9
    if not 0<sample['received_monotonic_s']<=started<ended<=guard:
        raise ValueError('calibration, lift and refusal clocks do not bind')
    table,=directory.glob('trial_001_telemetry_*/samples.csv')
    if rotation_file_errors(table,table.with_name('summary.json')):
        raise ValueError('paired rotation telemetry does not reproduce')
    with table.open(newline='') as stream:
        samples,crossing=timeline(csv.DictReader(stream),orientation(ref),sample['received_monotonic_s'],
                                  guard,degrees(MAX_ATTACHMENT_ROTATION_RAD))
    matched_branch=None
    if native_path:
        native=json.loads(native_path.read_text())['native_result']
        if (native['final_state']!='SUCCESS' or native['controlled_target_snapshot']!=task['controlled_target_snapshot']
                or paired_admission_errors(native['start_scene_admission'],task['start_scene_admission'])):
            raise ValueError('native peer is not a passing paired task')
        matched_branch=native['shared_grasp_selected_id']==task['selected_grasp_candidate_id']
    final=row['attachment']['physical']
    return dict(policy='fixed_loaded_lift_angle_replay_v1',source_commit=config['source_commit'],
        capture_sha256=sha256(raw).hexdigest(),telemetry_sha256=sha256(table.read_bytes()).hexdigest(),
        selected_branch=task['selected_grasp_candidate_id'],paired_native_same_branch=matched_branch,
        monitored_samples=len(samples),first_observed_crossing=crossing,
        crossing_during_lift=crossing is not None and started<=crossing['receipt_monotonic_s']<=ended,
        lift_sent_s=started,lift_completed_s=ended,refusal_s=guard,calibration_receipt_s=sample['received_monotonic_s'],
        translation_m=final['translation_m'],translation_limit_m=MAX_ATTACHMENT_TRANSLATION_M,
        rotation_deg=degrees(final['rotation_rad']),rotation_limit_deg=degrees(MAX_ATTACHMENT_ROTATION_RAD),
        hand_rotation_deg=rotation_distance_degrees(orientation(hand),orientation(row['hand_world'])),
        first_transfer_dispatched=False,physical_success=False,formal_slots=0)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--native-result',type=Path)
    a=p.parse_args()
    result=replay(a.capture,a.native_result)
    atomic(a.output,result)
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()

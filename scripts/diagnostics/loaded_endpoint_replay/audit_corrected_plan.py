"""Independently check the isolated corrected-scene plan-only receipt."""
import argparse
from math import dist, isfinite
from pathlib import Path

from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.resumable_experiment import atomic

from audit_overhead_reference import digest, read
from audit_reference_geometry import CLEARANCE_M, target, xyz


def audit(run):
    plan,result = (read(run/f'{name}.json') for name in ('plan','result'))
    names = ('corrected_reference','corrected_scene','corrected_transit_retime',
             'corrected_cartesian_request','corrected_cartesian_reply','corrected_approach_retime',
             'corrected_plan_result','goal-1')
    if (result['errors'] or not result['strict_shutdown'] or result['commands']
            or result['physical_grasp'] or result['qualification'] or plan['execute_pregrasp_sim']):
        raise ValueError('expected successful plan-only corrected-scene evaluation')
    if 'Received new action goal' in (run/'launch.log').read_text():
        raise ValueError('unexpected controller action')
    reference,scene,transit,request,reply,approach,receipt,goal = (
        read(run/f'{name}.json') for name in names)
    if plan['corrected_reference_sha256']!=digest(run/'corrected_reference.json'):
        raise ValueError('corrected reference changed')
    options = goal['planning_options']
    obj = target(options['planning_scene_diff']['world']['collision_objects'])
    if (not options['plan_only'] or options['replan'] or obj['header']['frame_id']!='panda_link0'
            or xyz(obj['pose'])!=reference['candidate_center_m']):
        raise ValueError('corrected planner did not use the candidate collision object')
    installed = target(scene['world']['collision_objects'])
    expected = xyz(obj['pose'])
    if installed['header']['frame_id']=='world':
        expected[2] += .72
    elif installed['header']['frame_id']!='panda_link0':
        raise ValueError('wrong installed collision object frame')
    if dist(expected,xyz(installed['pose']))>1e-9:
        raise ValueError('installed collision object differs')
    for name,witness in (('transit',transit),('approach',approach)):
        world = witness['source_scope']['world']['collision_objects']
        if target(world)!=installed or witness['source_scope']['robot_state']['attached_collision_objects']:
            raise ValueError('clearance bound to a different target or attached object')
        clearance = witness['minimum_world_clearance_m']
        if (not isfinite(clearance) or clearance<CLEARANCE_M or receipt[f'{name}_clearance_m']!=clearance
                or witness['clearance_samples']!=receipt[f'{name}_samples'] or not witness['clearance_samples']
                or witness['clearance_samples']!=witness['validated_samples']):
            raise ValueError('corrected clearance evidence differs')
    tip = request['waypoints'][-1]
    reached = receipt['measured_by_fk']
    pitch = None
    if 'pitch_candidate_sha256' in plan:
        path = run/'pitch_candidate.json'
        pitch = read(path)
        joint = request['start_state']['joint_state']
        command = dict(zip(joint['name'],joint['position'],strict=True))
        start = goal['request']['start_state']['joint_state']
        start_q = dict(zip(start['name'],start['position'],strict=True))
        from panda_manipulation.ik_consistency import ARM
        from panda_manipulation.start_scene_admission import HOME
        travel = transit['trajectory']['joint_trajectory']
        first_q,last_q = (dict(zip(travel['joint_names'],p['positions'],strict=True))
                          for p in (travel['points'][0],travel['points'][-1]))
        translation_fields = [key for key in ('depth_offset_mm','world_y_offset_mm') if key in pitch]
        candidate_id = (pitch['tilt_deg']==12.5 if not translation_fields else
                        pitch['tilt_deg']==20. and len(translation_fields)==1 and (
                            pitch.get('depth_offset_mm') in (-1.5,-3.) or
                            pitch.get('world_y_offset_mm') in (-6.,3.)))
        if (plan['pitch_candidate_sha256']!=digest(path) or not candidate_id or pitch['commands']
                or any(abs(start_q[j]-q)>.001 for j,q in zip(ARM,HOME[:7],strict=True))
                or set(first_q)!=set(ARM) or set(last_q)!=set(ARM)
                or any(abs(first_q[j]-start_q[j])>.001 or abs(last_q[j]-command[j])>.00051 for j in ARM)
                or [command[j] for j in ARM]!=pitch['pregrasp_joints_rad']
                or plan['goals'][0]['joints']!=pitch['pregrasp_joints_rad']
                or rotation_distance(tip,pitch['expected_grasp'])>1e-7):
            raise ValueError('screened candidate and trajectory bindings differ')
        if ('pregrasp_fk' not in receipt
                or dist(xyz(receipt['pregrasp_fk']),xyz(pitch['expected_pregrasp']))>.001
                or rotation_distance(receipt['pregrasp_fk'],pitch['expected_pregrasp'])>.01):
            raise ValueError('screened pregrasp FK differs')
    expected_position = (xyz(pitch['expected_grasp']) if pitch else reference['unvalidated_hand_endpoint_m'])
    if (request['header']['frame_id']!='panda_link0' or request['link_name']!='panda_hand'
            or not request['avoid_collisions'] or request['max_step']!=.001 or len(request['waypoints'])!=80
            or dist(xyz(tip),expected_position)>1e-9 or tip!=receipt['expected_endpoint']
            or reply['fraction']!=1. or reply['error_code']['val']!=1
            or not receipt['position_error_m']==dist(xyz(tip),xyz(reached))<=.001
            or not receipt['rotation_error_rad']==rotation_distance(tip,reached)<=.01
            or any(receipt[k] for k in ('commands','closure_authorized','qualification'))):
        raise ValueError('corrected terminal pose or plan-only boundary differs')
    return dict(policy='isolated_corrected_reference_plan_only_v1',result=receipt,
                **({'pitch_candidate':pitch,'pitch_candidate_sha256':plan['pitch_candidate_sha256']} if pitch else {}),
                evidence_sha256={name:digest(run/f'{name}.json') for name in (*names,'plan','result')},
                continuous_collision_proof=False,gripper_contact_validated=False,
                used_for_control=False,qualification=False)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.run)
    atomic(args.output,report)
    print(report['result'])

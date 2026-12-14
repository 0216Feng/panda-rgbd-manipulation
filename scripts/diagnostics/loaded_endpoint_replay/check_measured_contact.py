"""Predict contact from the same-run candidate and measured stopped joint state."""
import argparse
from math import dist, isfinite
from pathlib import Path

from moveit_msgs.msg import PlanningScene
from panda_manipulation.ik_consistency import ARM
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.set_message import set_message_fields

from audit_live_corrected_approach import audit
from audit_overhead_reference import digest, read
from check_corrected_contact import checker, contact_passed, parse_contacts
from check_standoff import arm, object_pose, save_request
from run import octets


def measured_arm(feedback, event, terminal):
    names = feedback['names']
    fingers = {'panda_finger_joint1','panda_finger_joint2'}
    if (len(names)!=9 or set(names)!=set(ARM)|fingers
            or feedback['candidate_ros_ns']!=event['ros_ns']
            or not 0<=event['ros_ns']-feedback['joint_stamp_ns']<=250_000_000
            or not 0<=feedback['receipt_age_s']<=.25):
        raise ValueError('joint feedback was not fresh and bound to the first candidate')
    q = dict(zip(names,feedback['positions'],strict=True))
    v = dict(zip(names,feedback['velocities'],strict=True))
    if (not all(isfinite(x) for x in (*q.values(),*v.values()))
            or any(abs(v[j])>(.02 if j in ARM else .002) for j in names)
            or any(abs(q[j]-.04)>.00005 for j in fingers)
            or any(abs(q[j]-terminal[j])>.001 for j in ARM)):
        raise ValueError('candidate did not coincide with the measured stopped open endpoint')
    return [q[j] for j in ARM]


def run(args):
    run,out = args.run,args.output.resolve()
    if out.exists() or not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected a fresh local diagnostic output')
    report = audit(run,args.source,args.survey,args.edge)
    if report!=read(run/'online_audit.json'):
        raise ValueError('live corrected approach audit differs')
    lease = read(run/'live_reference_lease.json')
    event = next(e for e in lease['events'] if e['state']=='CANDIDATE')
    if not event['ros_ns']<event['expires_ns'] or event['closure_authorized']:
        raise ValueError('expected observation-only candidate')
    feedback = read(run/'candidate_joint_feedback.json')
    if feedback['closure_authorized']:
        raise ValueError('joint witness is observation-only')
    terminal = read(run/'result.json')['execution']['approach']['final']['positions']
    joints = measured_arm(feedback['feedback'],event,terminal)
    scene_data = read(run/'live_corrected_scene.json')
    if dist(event['candidate_m'],scene_data['corrected_center_m'])>1e-9:
        raise ValueError('candidate does not match the corrected planning scene')

    source = args.old_motion/'2-1-1-0-1-0.cdr'
    prior = read(args.old_motion/'result.json')['paths']['2-1-1-0']['sections']['1'][0]
    if (not prior['admitted'] or prior['collision'] or digest(source)!=prior['request_sha256']
            or digest(args.parameters)!=read(args.old_motion/'plan.json')['parameters_sha256']):
        raise ValueError('offline contact model or original request differs')
    request = deserialize_message(source.read_bytes(),Query.Request)
    request.phase = 'ATTACHED_DESCENT'
    set_message_fields(request.waypoints[0],scene_data['corrected_hand_endpoint'])
    if dist(list(object_pose(request).position.as_dict().values()),event['candidate_m'])>1e-8:
        raise ValueError('expected hand-to-target transform differs')
    arm(request,joints)
    scene = PlanningScene()
    set_message_fields(scene,octets(scene_data['scene']))
    out.mkdir()
    (out/'scene-1.cdr').write_bytes(bytes(serialize_message(scene)))
    request_hash = save_request(out,'0',request)
    binary = args.build.resolve()/'check_loaded_endpoint'
    rows = parse_contacts(checker(binary,args.parameters.resolve(),out,['0 1'],'--grasp-contact','contact'))
    result = dict(policy='measured_corrected_contact_v1',contact_passed=contact_passed(rows),contacts=rows,
        candidate_to_joint_stamp_ns=event['ros_ns']-feedback['feedback']['joint_stamp_ns'],
        max_measured_joint_drift_rad=max(abs(q-terminal[j]) for j,q in zip(ARM,joints,strict=True)),
        input_sha256={name:digest(run/name) for name in (
            'online_audit.json','candidate_joint_feedback.json','live_corrected_scene.json','live_reference_lease.json')},
        checker_sha256=digest(binary),request_sha256=request_hash,
        scene_cdr_sha256=digest(out/'scene-1.cdr'),log_sha256=digest(out/'contact.log'),
        live_closure_permission=False,physical_grasp=False,qualification=False)
    atomic(out/'result.json',result)
    print(result['contact_passed'],rows,result['candidate_to_joint_stamp_ns'])


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','source','survey','edge','old-motion','build','parameters','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    run(parser.parse_args())

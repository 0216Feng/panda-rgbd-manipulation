"""Local diagnostic evidence for a refused command, never an execution input."""
import base64
from hashlib import sha256
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import RobotTrajectory
from rclpy.serialization import serialize_message,deserialize_message
from .shared_arm_timing import trajectory_digest
from .transfer_spline_projection import MAX_BYTES,MAX_WALL_S

POLICY='calibrated_projection_refusal_cdr_v1'
PREFIX='transfer spline worker refused: ValueError: transfer spline projection infeasible at every allowed margin: '


def identities():
    limits=Path(get_package_share_directory('moveit_resources_panda_moveit_config'))/'config/joint_limits.yaml'
    return {p.name:sha256(p.read_bytes()).hexdigest() for p in (
        limits,Path(__file__).with_name('transfer_spline_projection_worker.py'))}


def verify_event(event,trajectory,reason):
    if (event['phase']!='ATTACHED_TRANSFER' or event['step']!='ompl_to_pre_place'
            or event['executed'] or event['controller_commanded'] or not reason.startswith(PREFIX)
            or event['retimed_trajectory_sha256']!=trajectory_digest(trajectory)):
        raise ValueError('not a refused pre-dispatch calibrated transfer')


def record(event,trajectory,reason):
    verify_event(event,trajectory,reason)
    payload=bytes(serialize_message(trajectory))
    if not 0<len(payload)<=MAX_BYTES:raise ValueError('refusal CDR outside solver bound')
    return dict(policy=POLICY,reason=reason,retimed_sha256=event['retimed_trajectory_sha256'],
                cdr_sha256=sha256(payload).hexdigest(),cdr_b64=base64.b64encode(payload).decode('ascii'),
                runtime=identities(),calibrated_rest=True)


def decode(event):
    value=event['projection_refused_reference']
    if len(value['cdr_b64'])>4*((MAX_BYTES+2)//3):raise ValueError('oversized encoded refusal')
    payload=base64.b64decode(value['cdr_b64'],validate=True)
    if (not 0<len(payload)<=MAX_BYTES or sha256(payload).hexdigest()!=value['cdr_sha256']
            or value['runtime']!=identities()):raise ValueError('refusal bytes or replay model differ')
    trajectory=deserialize_message(payload,RobotTrajectory)
    verify_event(event,trajectory,value['reason'])
    # CDR alignment padding need not be byte-identical after reserialization.
    if (value['policy']!=POLICY or value['calibrated_rest'] is not True
            or value['retimed_sha256']!=event['retimed_trajectory_sha256']):
        raise ValueError('refusal event binding differs')
    return payload


def replay(event):
    payload=decode(event)
    result=subprocess.run([sys.executable,'-m','panda_manipulation.transfer_spline_projection_worker','--calibrated-rest'],
                          input=payload,capture_output=True,timeout=MAX_WALL_S)
    expected=event['projection_refused_reference']['reason']
    lines=result.stderr.decode(errors='replace').splitlines()
    if result.returncode==0 or result.stdout or not lines or expected!='transfer spline worker refused: '+lines[-1]:
        raise ValueError('original solver refusal not reproduced')
    return expected


def selected_event(result,sequence=None):
    """A refused input can be the original terminal or a verified, unsent retry predecessor."""
    task=result['pipeline_result']
    events=[e for e in task['arm_timing_events'] if 'projection_refused_reference' in e
            and (sequence is None or e['sequence']==sequence)]
    if len(events)!=1:
        raise ValueError('expected one retained refusal; specify its timing sequence if more than one exists')
    event=events[0];reason=event['projection_refused_reference']['reason']
    if event.get('projection_retry_refused') is True:
        from .projection_replan import verify_retry
        verify_retry(task)
    elif result['final_state']!='FAILED' or reason not in (task.get('failure_reason') or ''):
        raise ValueError('refusal is neither the terminal reason nor a verified retry predecessor')
    return event

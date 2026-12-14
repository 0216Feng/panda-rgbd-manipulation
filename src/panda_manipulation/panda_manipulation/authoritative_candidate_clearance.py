"""Bind candidate scoring to the full scene and the settled APPROACH_WORLD owner."""

from copy import deepcopy
import json

from .candidate_clearance_evidence import owner
from .execution_scene_readback import snapshot_errors
from .payload_contact_session import scene_snapshot
from .planning_world import scene_geometry_matches
from .shared_payload_contact import phase_errors
from .start_scene_admission import static_objects


ENDPOINT = '/evaluate_authoritative_candidate_clearance'
POLICY = 'authoritative_approach_candidate_clearance_v1'
FIELD = 'candidate_clearance_source_receipts'


def approach_owner(node):
    value = owner(node)
    if value['phase'] != 'APPROACH_WORLD':
        raise ValueError('authoritative candidate scoring requires a settled approach owner')
    return value


def verify_receipt(receipt, admission, event):
    initial = admission['active_scene']
    if (receipt['policy'] != POLICY or receipt['service'] != ENDPOINT or receipt['full'] is not True
            or type(receipt['candidate_id']) is not str or not receipt['candidate_id']
            or type(receipt['sequence']) is not int or receipt['sequence'] != event['sequence']
            or event['phase'] != 'APPROACH_WORLD' or event['apply_acknowledged'] is not True or event['errors']
            or initial['model_name'] != receipt['model_name']):
        raise ValueError('candidate scene receipt is outside its admitted approach phase')
    signature = initial['signature']
    if (not scene_geometry_matches(receipt['statics'], signature['objects'])
            or receipt['link_padding'] != signature['link_padding']
            or receipt['link_scale'] != signature['link_scale']):
        raise ValueError('candidate clearance used different static geometry, padding or scale')
    errors = snapshot_errors(event['expected'], receipt['ownership']) + phase_errors(receipt['ownership'], 'APPROACH_WORLD')
    if errors:
        raise ValueError('candidate clearance scene ownership: ' + '; '.join(errors))


def record_source(node, candidate_id, issued_owner, scene):
    if issued_owner != approach_owner(node):
        raise ValueError('candidate clearance ownership changed while awaiting source')
    if (scene.is_diff or scene.robot_state.is_diff or scene.robot_state.multi_dof_joint_state.joint_names
            or scene.world.octomap.octomap.data):
        raise ValueError('candidate scoring requires a complete admitted fixed-base scene')
    static = deepcopy(scene)
    static.world.collision_objects = [o for o in static.world.collision_objects if o.id != 'target_cube']
    admission = node.start_scene_admission
    # Runtime transforms can yield NumPy scalars. Compare the same JSON
    # representation as the admission receipt, without rounding coordinates.
    statics = json.loads(json.dumps(static_objects(static, admission['expected_geometry']), allow_nan=False))
    receipt = dict(policy=POLICY, service=ENDPOINT, candidate_id=candidate_id, full=True,
        sequence=issued_owner['sequence'], model_name=scene.robot_model_name,
        statics=statics, ownership=scene_snapshot(scene),
        link_padding=sorted([item.link_name, item.padding] for item in scene.link_padding),
        link_scale=sorted([item.link_name, item.scale] for item in scene.link_scale))
    verify_receipt(receipt, admission, node.payload_contact_session.events[-1])
    return receipt


def verify_selected_receipts(task):
    receipts = task.get(FIELD)
    if not isinstance(receipts, list) or not receipts or len(receipts) > 128:
        raise ValueError('qualified task lacks bounded authoritative candidate clearance evidence')
    events = task['payload_contact_events']
    for receipt in receipts:
        seq = receipt['sequence']
        if type(seq) is not int or not 1 <= seq <= len(events):
            raise ValueError('candidate clearance receipt references an unknown phase')
        verify_receipt(receipt, task['start_scene_admission'], events[seq-1])
    if not any(r['candidate_id'] == task['selected_grasp_candidate_id'] for r in receipts):
        raise ValueError('selected grasp candidate has no authoritative clearance receipt')

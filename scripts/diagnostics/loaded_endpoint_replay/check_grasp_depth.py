"""Screen one grasp translation axis at the original fixed 20-degree pitch."""
import argparse
from copy import deepcopy
from pathlib import Path
import sys

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from panda_manipulation.geometry import Vector3, rotate_vector
from panda_manipulation.ik_consistency import source_position_domains
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query

from audit_closure_sweep import grade
from audit_overhead_reference import digest, read
from check_corrected_contact import checker
from check_grasp_pitch import check_sections, set_hand_preserving_box
from check_standoff import arm, hand_goal, object_pose, save_request, spec
from run import solve


OFFSETS_MM = (0,-1.5,1.5,-3,3)
WORLD_Y_OFFSETS_MM = (0,-3,-6,3)
POLICIES = {'depth': 'isolated_grasp_depth_geometry_v1',
            'world-y': 'isolated_grasp_world_y_geometry_v1'}


def depth_hand(original, offset_mm):
    delta = rotate_vector(Vector3(0.,0.,offset_mm*.001),original.orientation)
    return original.translated(delta.x,delta.y,delta.z)


def translated_hand(original, offset_mm, axis):
    if axis == 'depth':
        return depth_hand(original, offset_mm)
    if axis == 'world-y' and original.frame_id == 'panda_link0':
        return original.translated(0.,offset_mm*.001,0.)
    raise ValueError('world-Y screen requires the axis-aligned Panda base')


def source_hand(request):
    hand = spec(request.waypoints[0])
    if request.header.frame_id != 'panda_link0':
        raise ValueError('expected a Panda-base grasp waypoint')
    return type(hand)('panda_link0',hand.position,hand.orientation)


def run(args):
    source,out = args.source,args.output.resolve()
    if not out.is_relative_to((Path.cwd()/'artifacts/runs').resolve()):
        raise ValueError('expected a local diagnostic output')
    prior = read(source/'result.json')
    if (not prior['contact_passed'] or not prior['lift_passed'] or prior['commands']
            or digest(source/'0.cdr')!=prior['requests_sha256']['0']
            or digest(source/'scene-1.cdr')!=prior['scene_cdr_sha256']
            or digest(args.parameters)!=prior['input_sha256']['parameters']):
        raise ValueError('expected unchanged corrected contact evidence')
    sys.path.insert(0,str(args.fk_build.resolve()))
    import endpoint_fk
    urdf = yaml.safe_load(args.parameters.read_text())['payload_prediction_server']['ros__parameters']['robot_description']
    fk = endpoint_fk.EndpointFk(urdf)
    domains = source_position_domains(urdf)
    low,high = (np.asarray(domains[k]) for k in ('lower_bounds','upper_bounds'))
    original = deserialize_message((source/'0.cdr').read_bytes(),Query.Request)
    box = object_pose(original)
    hand = source_hand(original)
    out.mkdir()
    rows = []
    offsets = OFFSETS_MM if args.axis == 'depth' else WORLD_Y_OFFSETS_MM
    for index,offset in enumerate(offsets):
        folder = out/str(index)
        folder.mkdir()
        (folder/'scene-1.cdr').write_bytes((source/'scene-1.cdr').read_bytes())
        req = deepcopy(original)
        if offset:
            set_hand_preserving_box(req,translated_hand(hand,offset,args.axis),box)
        solved = solve(fk,hand_goal(req),arm(original),low,high)
        row = dict(offset_mm=offset,ik=solved['kinematic'],position_error_m=solved['pos_m'],
                   rotation_error_rad=solved['rot_rad'])
        rows.append(row)
        if solved['kinematic']:
            arm(req,solved['joints'])
            row['grasp_request_sha256'] = save_request(folder,'0',req)
            row['closure'] = grade(checker(args.binary.resolve(),args.parameters.resolve(),
                                           folder,['0 1'],'--closure-sweep','closure'))
            if row['closure']['passed']:
                row.update(check_sections(req,fk,low,high,folder,args.binary.resolve(),args.parameters.resolve()))
        row['logs_sha256'] = {p.name:digest(p) for p in sorted(folder.glob('*.log'))}
    atomic(out/'result.json',dict(policy=POLICIES[args.axis],rows=rows,
        source_sha256=digest(source/'result.json'),checker_sha256=digest(args.binary),
        parameters_sha256=digest(args.parameters),commands=False,qualification=False,physical_grasp=False))
    for row in rows:
        print(row['offset_mm'],row['ik'],row.get('closure',{}).get('passed'),
              [(k,row.get(k,{}).get('passed'),row.get(k,{}).get('minimum_world_clearance_m'))
               for k in ('approach','lift')])


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source','output','binary','parameters','fk-build'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--axis',choices=tuple(POLICIES),default='depth')
    run(parser.parse_args())

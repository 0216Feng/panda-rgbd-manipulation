"""Replay the two-endpoint geometry and full-check receipts of the negative-Y study."""
import argparse
from math import dist
from pathlib import Path

from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from rclpy.serialization import deserialize_message
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.velocity_limited_descent import MIN_SUFFIX_CLEARANCE
from audit_closure_sweep import grade
from check_standoff import digest, hand_goal, object_pose, read


def audit(root, survey_path, expected_sha):
    if digest(survey_path)!=expected_sha:raise ValueError('survey hash differs')
    contract=read(survey_path)['pipeline_result']['shared_grasp_contract']
    rows=read(root/'result.json')['rows']
    groups={False:[],True:[]}
    for index,row in enumerate(rows):
        folder=root/str(index)
        requests=[]
        for i,key in enumerate(('target_center','place_center')):
            path=folder/f'{i}.cdr'
            if digest(path)!=row[f'request_{i}_sha256']:raise ValueError('request digest differs')
            req=deserialize_message(path.read_bytes(),Query.Request)
            obj=object_pose(req).as_dict(); want=contract[key]
            if (dist([obj['position'][k] for k in 'xyz'],[want['position'][k] for k in 'xyz'])>1e-8
                    or rotation_distance(obj,want)>1e-7
                    or max(abs(a-b) for a,b in zip(hand_goal(req),row['goals'][i],strict=True))>1e-10):
                raise ValueError('object or hand goal differs')
            requests.append(req)
        a,b=(q.payload.pose for q in requests)
        if (dist([getattr(a.position,k) for k in 'xyz'],[getattr(b.position,k) for k in 'xyz'])>1e-10 or
                dist([getattr(a.orientation,k) for k in 'xyzw'],[getattr(b.orientation,k) for k in 'xyzw'])>1e-10):
            raise ValueError('pick/place do not use the same payload transform')
        pick,place=(v['kinematic'] for v in row['exact'])
        if pick!=('closure' in row) or place!=('loaded' in row):raise ValueError('exact-check coverage differs')
        if pick and grade((folder/'closure.log').read_text())!=row['closure']:raise ValueError('closure replay differs')
        if place:
            line,=[s.split() for s in (folder/'loaded-0.log').read_text().splitlines() if s.startswith('ENDPOINT ')]
            if line[1]!='1' or line[4]!='1' or (line[5]=='1')!=row['loaded']['collision']:
                raise ValueError('loaded endpoint replay differs')
        released=place and not row['loaded']['collision']
        if released!=('release' in row):raise ValueError('release check skipped or fabricated')
        if released:
            line,=[s.split() for s in (folder/'released-0.log').read_text().splitlines() if s.startswith('RELEASE ')]
            gap=None if line[6]=='NA' else float(line[6])
            if (gap!=row['release']['clearance_m'] or (line[5]=='COLLISION')!=row['release']['collision'] or
                    dist([float(v) for v in line[2:5]],[contract['place_center']['position'][k] for k in 'xyz'])>2e-5):
                raise ValueError('released object readback differs')
            released=gap is not None and gap>=MIN_SUFFIX_CLEARANCE
        groups[row['movable']].append((row['candidate'],row['seed'],pick,place,pick and place,released,
                                       row.get('closure',{}).get('passed',False)))
    if (len(groups[False])!=6 or len(set(x[:2] for x in groups[False]))!=6 or
            [x[:2] for x in groups[False]]!=[x[:2] for x in groups[True]]):
        raise ValueError('unmatched cases')
    return {label:dict(zip(('pick_pose','place_pose','both_poses','release','valid_closure'),
                            (sum(x[i] for x in groups[movable]) for i in range(2,7)),strict=True))
            for movable,label in ((False,'fixed'),(True,'movable'))}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('survey',type=Path)
    parser.add_argument('survey_sha256')
    args=parser.parse_args()
    print(audit(args.root,args.survey,args.survey_sha256))

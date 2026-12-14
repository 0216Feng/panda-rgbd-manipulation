"""Position-only transfer proposal bound to a matching measured planning query."""
from hashlib import sha256
import json
from math import dist,isfinite
from pathlib import Path
import re

from .carry_time_law import ARM
from .shared_arm_timing import trajectory_digest

POLICY='flat_pad_geometric_hint_preflight_v1'
MAX_BYTES=1_000_000
MAX_ENDPOINT_ARC_RAD=.005
BLEND_FRACTION=.05
IDENTITY=('robot_description_sha256','robot_description_semantic_sha256','world_sha256')


def validate(value):
    from .pick_plan_pipeline import PANDA_JOINT_LIMITS
    expected={'policy','candidate_id','measured_seed','joint_names','joint_positions',
        'original_hint_capture_sha256','live_revalidation_required','controller_requested',*IDENTITY}
    if (not isinstance(value,dict) or set(value)!=expected or value['policy']!=POLICY
            or type(value['measured_seed']) is not int or value['measured_seed']!=2
            or not isinstance(value['candidate_id'],str) or not value['candidate_id']
            or value['joint_names']!=ARM or value['live_revalidation_required'] is not True
            or value['controller_requested'] is not False
            or any(not isinstance(value[k],str) or not re.fullmatch('[0-9a-f]{64}',value[k])
                   for k in (*IDENTITY,'original_hint_capture_sha256'))):
        raise ValueError('invalid position-only transfer hint schema')
    points=value['joint_positions']
    if (not isinstance(points,list) or not 2<=len(points)<=4096
            or any(not isinstance(q,list) or len(q)!=7 or any(type(v) not in (int,float) or not isfinite(v)
                or not PANDA_JOINT_LIMITS[n][0]<=v<=PANDA_JOINT_LIMITS[n][1] for n,v in zip(ARM,q)) for q in points)
            or any(dist(a,b)>.08 for a,b in zip(points,points[1:]))):
        raise ValueError('transfer hint joint positions are invalid or too sparse')
    return value


def load(path,expected_sha):
    if not re.fullmatch('[0-9a-f]{64}',expected_sha):raise ValueError('missing transfer hint SHA-256')
    with Path(path).open('rb') as stream:raw=stream.read(MAX_BYTES+1)
    if len(raw)>MAX_BYTES or sha256(raw).hexdigest()!=expected_sha:
        raise ValueError('transfer hint bytes exceed capacity or differ from the declared hash')
    return validate(json.loads(raw))


def adapt(fixture,start,end):
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from .pick_plan_pipeline import PANDA_JOINT_LIMITS
    points=fixture['joint_positions']
    if any(len(q)!=7 or any(type(v) not in (int,float) or not isfinite(v) for v in q) for q in (start,end)):
        raise ValueError('fresh transfer hint endpoints malformed')
    arcs=[dist(start,points[0]),dist(end,points[-1])]
    if max(arcs)>MAX_ENDPOINT_ARC_RAD:return None,arcs
    length=[0.]
    for a,b in zip(points,points[1:]):length.append(length[-1]+dist(a,b))
    if length[-1]<=0.:raise ValueError('transfer hint has no geometric length')
    first=[v-w for v,w in zip(start,points[0])];last=[v-w for v,w in zip(end,points[-1])]
    result=[]
    for point,arc in zip(points,length):
        progress=arc/length[-1]
        a=max(0.,1.-progress/BLEND_FRACTION);b=max(0.,1.-(1.-progress)/BLEND_FRACTION)
        result.append([value+a*x+b*y for value,x,y in zip(point,first,last)])
    result[0]=list(start);result[-1]=list(end)
    if any(not PANDA_JOINT_LIMITS[n][0]<=v<=PANDA_JOINT_LIMITS[n][1] for q in result for n,v in zip(ARM,q)):
        return None,arcs
    trajectory=RobotTrajectory()
    trajectory.joint_trajectory.joint_names=ARM
    trajectory.joint_trajectory.points=[JointTrajectoryPoint(positions=q) for q in result]
    return trajectory,arcs


def query_endpoints(query):
    from .loaded_transfer_length_bound import GOAL_TOLERANCE_RAD
    state=query['start_state']['joint_state']
    names,positions=state['name'],state['position']
    if len(names)!=9 or len(set(names))!=9 or len(positions)!=9:
        raise ValueError('fresh hint query has incomplete measured state')
    start=dict(zip(names,positions))
    goal,=query['motion_plan_request']['goal_constraints']
    items=goal['joint_constraints']
    if ([entry['joint_name'] for entry in items]!=ARM or any(entry['tolerance_above']!=GOAL_TOLERANCE_RAD
            or entry['tolerance_below']!=GOAL_TOLERANCE_RAD for entry in items)):
        raise ValueError('fresh hint query lacks the verified loaded joint target')
    return [start[n] for n in ARM],[entry['position'] for entry in items]


def scope_errors(fixture,identity,candidate):
    return [key+' differs' for key in IDENTITY if fixture[key]!=identity.get(key)]+(
        ['candidate differs'] if candidate!=fixture['candidate_id'] else [])


def propose(node,branch,fresh,report):
    fixture=node.transfer_geometric_hint
    if fixture is None or branch['seed_index']!=fixture['measured_seed']:return fresh
    query=node.private_prediction_events[report['private_prediction_sequence']-1]['request']
    if query['source_phase']!='ATTACHED_TRANSFER' or query['phase']!='ATTACHED_TRANSFER' or query['mode']!=2:
        raise ValueError('transfer hint requires a fresh measured loaded planning response')
    start,end=query_endpoints(query)
    original=fresh.joint_trajectory
    if (list(original.joint_names)!=ARM or len(original.points)<2 or dist(start,original.points[0].positions)>1e-8
            or any(abs(a-b)>.002+1e-8 for a,b in zip(end,original.points[-1].positions))):
        raise ValueError('fresh planning response does not preserve the measured start and goal')
    errors=scope_errors(fixture,node.start_scene_admission,node.candidate['candidate_id'])
    output,arcs=(None,None) if errors else adapt(fixture,start,end)
    report['geometric_hint']=dict(policy=POLICY,fixture_sha256=node.transfer_geometric_hint_sha256,
        applied=output is not None,start_positions=start,goal_positions=end,endpoint_arc_rad=arcs,scope_errors=errors,
        output_trajectory_sha256=trajectory_digest(output) if output is not None else None,
        fresh_plan_sha256=trajectory_digest(fresh))
    return output if output is not None else fresh


def readback_errors(task,fixture,expected_sha):
    try:
        if task.get('transfer_geometric_hint_sha256','')!=expected_sha:
            raise ValueError('actual transfer hint hash differs')
        for execution in task.get('loaded_reverse_execution_audits',[]):
            for branch in execution['branches']:
                for report in branch['checks']:
                    record=report.get('geometric_hint')
                    if record is None:continue
                    if (fixture is None or report['stage']!='transfer' or branch['seed_index']!=fixture['measured_seed']
                            or record['policy']!=POLICY or record['fixture_sha256']!=expected_sha
                            or not re.fullmatch('[0-9a-f]{64}',record['fresh_plan_sha256'])):
                        raise ValueError('unexpected or malformed geometric hint report')
                    sequence=report['private_prediction_sequence'];events=task['private_prediction_events']
                    if type(sequence) is not int or not 1<=sequence<=len(events):
                        raise ValueError('hint report lacks its fresh planning query')
                    event=events[sequence-1]
                    query=event['request'];start,end=query_endpoints(query)
                    if (event['sequence']!=sequence or event['errors'] or event['executed'] is not False
                            or query['source_phase']!='ATTACHED_TRANSFER' or query['phase']!='ATTACHED_TRANSFER' or query['mode']!=2
                            or start!=record['start_positions'] or end!=record['goal_positions']):
                        raise ValueError('hint evidence does not match its fresh planning query')
                    errors=scope_errors(fixture,task['start_scene_admission'],task['selected_grasp_candidate_id'])
                    output,arcs=(None,None) if errors else adapt(fixture,start,end)
                    sha=trajectory_digest(output) if output is not None else None
                    if (record['scope_errors']!=errors or record['endpoint_arc_rad']!=arcs
                            or record['applied'] is not (output is not None) or record['output_trajectory_sha256']!=sha):
                        raise ValueError('hint proposal does not replay from the verified fixture')
                    if output is not None:
                        screen=branch.get('duration_screen')
                        if branch['passed'] and (not screen or screen['outcome']!='ACCEPTED'):
                            raise ValueError('hint proceeded without fresh retiming checks')
                        if screen and screen.get('input_sha256',sha)!=sha:
                            raise ValueError('hint retiming input differs from the replayed proposal')
        return []
    except (ValueError,KeyError,TypeError,AttributeError,IndexError) as error:
        return ['transfer geometric hint evidence: '+str(error)]

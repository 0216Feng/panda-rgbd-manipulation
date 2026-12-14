"""Explicit upright-box endpoint admission; never a robot/path collision proof."""
from hashlib import sha256
from math import isfinite, sqrt
from pathlib import Path

from .planning_world import collision_world_scene

POLICY = 'explicit_upright_object_goal_v1'
HEIGHT_M = .041


def center(xy):
    if (not isinstance(xy, (list, tuple)) or len(xy) != 2
            or any(type(v) not in (int, float) or not isfinite(v) for v in xy)):
        raise ValueError('placement XY requires two finite numbers')
    return [float(xy[0]), float(xy[1]), HEIGHT_M]


def launch_arguments(xy):
    if xy is None:
        return []
    goal = center(xy)
    return [f'place_x:={goal[0]:.17g}', f'place_y:={goal[1]:.17g}']


def admit(world, mounting, xy):
    goal = center(xy)
    scene = collision_world_scene(world, mounting)
    payload = next(b for b in scene['boxes'] if b['id'] == 'target_cube')
    table = next(b for b in scene['boxes'] if b['id'] == 'table')
    half = [v / 2 for v in payload['size']]
    if any(abs(goal[i]-table['pose_xyz'][i])+half[i] > table['size'][i]/2-.005 for i in (0, 1)):
        raise ValueError('placement footprint is outside the supported table interior')
    gap = goal[2]-half[2]-table['pose_xyz'][2]-table['size'][2]/2
    if not 0 < gap <= .002:
        raise ValueError('placement bottom must be above the table within 2 mm')
    separations = []
    for box in scene['boxes']:
        if box['id'] == 'target_cube':
            continue
        separation = max(abs(goal[i]-box['pose_xyz'][i])-half[i]-box['size'][i]/2 for i in range(3))
        if separation <= 0:
            raise ValueError('placement object intersects or touches '+box['id'])
        separations.append(dict(object_id=box['id'],separating_axis_gap_m=separation))
    for plane in scene['planes']:
        normal = plane['coefficients'][:3];norm = sqrt(sum(v*v for v in normal))
        distance = (sum(normal[i]*(goal[i]-plane['pose_xyz'][i]) for i in range(3))
                    +plane['coefficients'][3])/norm
        extent = sum(abs(normal[i])*half[i] for i in range(3))/norm
        if distance <= extent:
            raise ValueError('placement object intersects or touches '+plane['id'])
    return dict(policy=POLICY,frame_id='panda_link0',object_center=goal,object_size=payload['size'],
        settled_center_world=[goal[0]+scene['base_translation_world'][0],goal[1]+scene['base_translation_world'][1],
            table['pose_xyz'][2]+table['size'][2]/2+half[2]+scene['base_translation_world'][2]],
        orientation_xyzw=[0.,0.,0.,1.],world_sha256=sha256(Path(world).read_bytes()).hexdigest(),
        mounting_sha256=sha256(Path(mounting).read_bytes()).hexdigest(),separations=separations,
        endpoint_admitted=True,robot_clearance_verified=False,path_verified=False)


def readback_errors(backend, goal, task, physical):
    """Require actual requested goal and independently recompute settled XYZ error."""
    try:
        wanted = goal['object_center']
        if backend == 'native':
            actual = task['place_goal_base_m']
        elif backend == 'python':
            position = task['shared_grasp_contract']['place_center']['position']
            actual = [position[k] for k in 'xyz']
        else:
            raise ValueError('unknown placement backend')
        if (not isinstance(actual,list) or len(actual)!=3
                or any(type(v) not in (int,float) or not isfinite(v) for v in actual)
                or any(abs(a-b)>1e-9 for a,b in zip(actual,wanted))):
            raise ValueError('runtime object goal differs from admitted endpoint')
        if backend == 'native':
            pose = physical['final_pose']
            if (not isinstance(pose,list) or len(pose)!=3
                    or any(type(v) not in (int,float) or not isfinite(v) for v in pose)):
                raise ValueError('complete finite physical XYZ pose required')
            final = pose
            measured = physical['place_error_m']
        else:
            final = [physical['final_'+axis] for axis in 'xyz']
            measured = physical['place_error_m']
        if (any(type(v) not in (int,float) or not isfinite(v) for v in final)
                or type(measured) not in (int,float) or not isfinite(measured)):
            raise ValueError('finite physical placement measurement required')
        error = sqrt(sum((a-b)**2 for a,b in zip(final,goal['settled_center_world'])))
        if abs(error-measured)>1e-8:
            raise ValueError('physical XYZ error does not reference the admitted settled object goal')
        return []
    except (ValueError, KeyError, TypeError, IndexError) as error:
        return ['explicit object placement goal: '+str(error)]

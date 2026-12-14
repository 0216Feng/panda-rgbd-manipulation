"""Test the 120 mm loaded descent and open retreat around a screened native release endpoint."""
from copy import deepcopy
from math import isfinite
import subprocess

import numpy as np
from rclpy.serialization import deserialize_message,serialize_message
from panda_manipulation_cpp.endpoint_fk import EndpointFk
from panda_manipulation_cpp.srv import EvaluatePayloadPrediction as Query
from panda_manipulation.ik_consistency import source_position_domains
from generate_fused_placement import projection_solver
from replay_certified_carry_pair import require


def inspect(folder,index,row,params,world_object,binary):
    goal=np.array(row['hand'])
    fk=EndpointFk(params['robot_description'])
    limits=source_position_domains(params['robot_description'])
    solve,_=projection_solver(fk,goal[3:],np.array(limits['lower_bounds']),np.array(limits['upper_bounds']))
    base=deserialize_message((folder/f'{index}.cdr').read_bytes(),Query.Request)
    qs=[np.array(row['joints'])]
    for i in range(1,121):
        qs.append(solve(qs[-1],goal[:3]+[0,0,i*.001]))
    report=dict(wrist=row['wrist'],branch=row['branch'],height_m=.12,physical=False,timed=False)
    for phase,mode,prefix in [('loaded_descent','--edges',1),('open_retreat','--release-edges',2)]:
        req=deepcopy(base)
        if phase=='open_retreat':
            req.phase='RELEASED_CLEARANCE';req.payload=deepcopy(world_object)
        for i,q in enumerate(qs):
            req.start_state.joint_state.position=list(q)+(list(base.start_state.joint_state.position[-2:]) if prefix==1 else [.035,.035])
            h=req.waypoints[0];h.position.x,h.position.y,h.position.z=(goal[:3]+[0,0,i*.001]).tolist()
            h.orientation.x,h.orientation.y,h.orientation.z,h.orientation.w=goal[3:].tolist()
            (folder/f'{prefix}-{i}.cdr').write_bytes(serialize_message(req))
        # Geometry of a linear joint edge is reversible. The checker expects ascending z.
        schedule=folder/f'{phase}.txt'
        schedule.write_text(''.join(f'{prefix}-{i} 0 {prefix}-{i+1}\n' for i in range(120)))
        log=folder/f'{phase}.log'
        with log.open('x') as stream:
            subprocess.run([str(binary),str(folder),str(schedule),mode,'--ros-args','--params-file',str(folder/'model.yaml')],
                           stdout=stream,stderr=subprocess.STDOUT,timeout=90,check=True)
        edges=[]
        for line in log.read_text().splitlines():
            if not line.startswith('EDGE '):continue
            _,idx,count,coll,pos,rot,gap,body,obj=line.split()
            n,c=int(count),int(coll);p,r=float(pos),float(rot);g=None if gap=='NA' else float(gap)
            require(idx==f'{prefix}-{len(edges)}' and n>=5 and 0<=c<=n and all(map(isfinite,(p,r)))
                    and ((g is None)==(c==n)) and (g is None or isfinite(g) and body!='NA' and obj!='NA'),
                    'inconsistent edge sample')
            edges.append(dict(samples=n,collisions=c,position_error_m=p,angle_error_rad=r,
                              gap_m=g,body=body,obstacle=obj,height_mm=len(edges)))
        require(len(edges)==120,'incomplete edge coverage')
        measured=[s for s in edges if s['gap_m'] is not None]
        closest=min(measured,key=lambda s:s['gap_m']) if measured else None
        travel=list(reversed(edges)) if prefix==1 else edges
        refused=[s for s in travel if s['collisions'] or s['position_error_m']>1e-5 or s['angle_error_rad']>1e-5
                 or prefix==1 and (s['gap_m'] is None or s['gap_m']<.005)]
        report[phase]=dict(edges=len(edges),samples=sum(e['samples'] for e in edges),
            collision_samples=sum(e['collisions'] for e in edges),minimum=closest,
            first_refused_edge_in_travel_order=next(iter(refused),None),passed=not refused)
    print(report,flush=True)
    return report

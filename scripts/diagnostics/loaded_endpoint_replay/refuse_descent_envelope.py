"""Negative control for the fast verifier: same final-stage command, enlarged fixture."""
import argparse
from pathlib import Path
from shutil import copyfile
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message
from audit_fresh_outside_chain import load_cdr
from check_corrected_contact import checker
from inspect_endpoint_sensors import ROOT,read,digest,atomic,require


def run(root,binary,out):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh private output required')
    source=root/'envelope_placement';ref=read(source/'result.json')
    require(ref['passed']==7 and ref['checker_sha256']==digest(binary),'need accepted reference')
    scene=load_cdr(source/'scene-0.cdr',PlanningScene);out.mkdir()
    box,=[b.primitives[0] for b in scene.world.collision_objects if b.id=='obstacle_block']
    box.dimensions=[n+.008 for n in box.dimensions]  # Four millimetres more support in every direction.
    (out/'scene-0.cdr').write_bytes(serialize_message(scene))
    for i in range(27):copyfile(source/f'family-{i}.cdr',out/f'family-{i}.cdr')
    cfg=root/'generated/matched_params.yaml';base=root/'cruise_placement/stage_6'
    for i in range(27):
        copyfile(base/f'{i}.cdr',out/f'{i}.cdr');copyfile(base/'command.cdr',out/f'{i}-spline.cdr')
    def verdict(text):
        rows=[s.split() for s in text.splitlines() if s.startswith('SPLINE ')]
        require(rows and all(r[2]=='SAMPLED' for r in rows),'missing geometry verdict')
        return [float(r[5]) if r[5]!='NA' else None for r in rows],all(int(r[4])==0 and r[5]!='NA' and float(r[5])>=.005 for r in rows)
    grid,passes=verdict(checker(binary,cfg,out,[f'{i} 0' for i in range(27)],'--descent-spline','grid'))
    envelope,accept=verdict(checker(binary,cfg,out,['13 0'],'--envelope-descent-spline','envelope'))
    require(len(grid)==27 and len(envelope)==1 and not passes and not accept,'enlarged obstacle not refused')
    atomic(out/'result.json',dict(reference_sha256=digest(source/'result.json'),checker_sha256=digest(binary),
          synthetic_obstacle_expansion_per_face_m=.004,grid_pass=passes,envelope_pass=accept,grid_gaps_m=grid,
          envelope_gap_m=envelope[0],physical_scene_changed=False,command_sent=False))
    print('enlarged obstacle refused:',min(v for v in grid if v is not None),envelope[0])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','binary','out'):p.add_argument(k,type=Path)
    a=p.parse_args();run(*(v.resolve() for v in vars(a).values()))

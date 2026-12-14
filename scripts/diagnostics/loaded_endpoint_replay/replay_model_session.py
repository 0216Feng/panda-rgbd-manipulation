"""Check request isolation: accept, change the obstacle and refuse, restore and accept again."""
import argparse
from shutil import copyfile
from pathlib import Path
from panda_manipulation.model_check_session import GenerationSession
from check_corrected_contact import checker
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic


def run(root,binary,out):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local output only')
    ref=root/'envelope_placement';bad=root/'enlarged_fixture_control'
    require(read(ref/'result.json')['passed']==7 and not read(bad/'result.json')['envelope_pass'],'missing reference contrast')
    out.mkdir();cfg=root/'generated/matched_params.yaml';rows=[]
    for i in range(27):copyfile(ref/f'family-{i}.cdr',out/f'family-{i}.cdr')
    for f in ('6.cdr','6-spline.cdr'):copyfile(ref/f,out/f)
    worker=GenerationSession(binary,cfg,out);worker.bind()
    try:
        for k,source in enumerate((ref,bad,ref)):
            copyfile(source/'scene-0.cdr',out/'scene-0.cdr')
            text=checker(binary,cfg,out,['6 0'],'--envelope-descent-spline',f'check_{k}')
            line,=[l for l in text.splitlines() if l.startswith('SPLINE 6 ')]
            fields=line.split();gap=float(fields[5])
            require(fields[2]=='SAMPLED' and (int(fields[4])==0 and gap>=.005)==(k!=1),'scene refusal or recovery differs')
            rows.append(dict(scene_sha256=digest(source/'scene-0.cdr'),gap_m=gap,record=line))
    finally:worker.unbind(len(rows)==3)
    require(rows[0]==rows[-1] and worker.jobs==3,'restored scene differs')
    atomic(out/'result.json',dict(checker_sha256=digest(binary),records=rows,queries=worker.jobs,commands=False));print(rows)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('root','binary','out'):p.add_argument(k,type=Path)
    a=p.parse_args();run(*(p.resolve() for p in vars(a).values()))

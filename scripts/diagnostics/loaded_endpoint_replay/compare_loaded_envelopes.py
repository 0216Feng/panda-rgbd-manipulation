"""Read-only comparison: same physical-run command, same inputs, single enclosing box vs full grid."""
import argparse
from pathlib import Path
from shutil import copyfile
import time
from check_corrected_contact import checker
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic


def run(root,binary,out):
    require(all(p.is_relative_to(ROOT/'artifacts/runs') for p in (root,binary,out)) and not out.exists(),'fresh local replay only')
    out.mkdir();results=[]
    for phase,folder in [('lift','before_lift_sweep'),('transfer','before_transfer_sweep')]:
        d=root/folder;dest=out/phase;dest.mkdir();prior=read(d/'result.json');begin=time.monotonic()
        require(prior['passes']==len(prior['cases'])==27,'no accepted full reference')
        path=d/'13-spline.cdr'
        for i in range(27):
            copyfile(d/f'{i}.cdr',dest/f'{i}.cdr')
            require((d/f'{i}-spline.cdr').read_bytes()==path.read_bytes(),'reference trajectories differ')
        for f in ('13-spline.cdr','scene-13.cdr'):copyfile(d/f,dest/f)
        t=time.monotonic()
        raw=checker(binary,root/'generated/matched_params.yaml',dest,['13 13'],f'--envelope-{phase}-spline','bound')
        line,=[l for l in raw.splitlines() if l.startswith('SPLINE 13 ')];f=line.split()
        fk,=[l for l in raw.splitlines() if l.startswith(('LIFT_FK 13 ','CARRY_FK 13 '))]
        req=prior['cases'][13].get('checker_record') or prior['cases'][13]['record']
        grid=min(r['clearance_m'] for r in prior['cases'])
        require(f[2:5]==req.split()[2:5] and .005<=float(f[5])<=grid+1e-7 and
                all(0<=float(x)<=lim for x,lim in zip(fk.split()[2:],(.001,.01,.002))),'envelope replay failed')
        results.append(dict(phase=phase,grid_min_m=grid,envelope_min_m=float(f[5]),spline_sha256=digest(path),
                            check_s=time.monotonic()-t,total_s=time.monotonic()-begin))
    atomic(out/'result.json',dict(source_sha256=digest(root/'result.json'),checker_sha256=digest(binary),results=results,
        command_sent=False,qualification=False));print(results)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('source','checker','output'):p.add_argument(k,type=Path)
    a=p.parse_args();run(*(v.resolve() for v in vars(a).values()))

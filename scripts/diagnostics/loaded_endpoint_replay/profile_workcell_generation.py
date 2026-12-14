"""Matched source-generation cost on a WSL mount and Linux scratch; never runs a controller."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory
import tarfile
import time
from math import isclose
from fresh_outside_source import screen_observation
from panda_manipulation.geometry import PoseSpec,Vector3,Quaternion
from inspect_endpoint_sensors import ROOT,read,digest,require,atomic


def same_decisions(a,b):
    if type(a)!=type(b):return False
    if isinstance(a,dict):return a.keys()==b.keys() and all(same_decisions(v,b[k]) for k,v in a.items())
    if isinstance(a,list):return len(a)==len(b) and all(same_decisions(x,y) for x,y in zip(a,b))
    if isinstance(a,float):return isclose(a,b,rel_tol=0,abs_tol=1e-6)
    return a==b


def run(root,out,persist=False,compact=False,fast=False,session_binary=None):
    require(all(d.is_relative_to(ROOT/'artifacts/runs') for d in (root,out)) and not out.exists(),'fresh local output required')
    ref=read(root/'reference.json');admission=read(root/'initial.json');g=read(root/'generated/result.json')
    plan=read(root/'plan.json');world=root/'world.sdf'
    require(digest(world)==admission['world_sha256']==plan['world_sha256'] and plan['bisector'],'source world differs')
    checker=ROOT/'artifacts/runs/bisector_open_edge_build_20261119/check_loaded_endpoint'
    require(digest(checker)==plan['vertical_checker_sha256'],'unmatched checker')
    target=PoseSpec('panda_link0',Vector3(*ref['position_m']),Quaternion(0.,0.,0.,1.))
    meta=dict(live_observation_sha256=digest(root/'reference.json'),live_admission_sha256=digest(root/'initial.json'))
    out.mkdir();rows=[]
    for label,parent in ([('verified_bundle' if compact else 'verified_copy',out)] if persist else [('mounted_before',out),('linux_scratch',Path('/tmp')),('mounted_after',out)]):
        with TemporaryDirectory(dir=parent,prefix='paired-generation-') as temp:
            gen=Path(temp)/'generated';t=time.monotonic()
            def fresh(dest):return screen_observation(admission,target,ROOT/'artifacts/runs/panda_analytic_adapter_20261119',dest,meta,
                balance=True,vertical_checker=checker,visibility_world=world,bisector=True,fast_sections=fast,session_binary=session_binary)
            if persist:
                from native_generation import generate
                result=generate(gen,fresh,compact=compact)
            else:result=fresh(gen)
            elapsed=time.monotonic()-t
            expected=g
            if session_binary:
                require(result['model_session_jobs']>1,'model was not reused')
                expected=dict(g,checker_sha256=digest(session_binary),vertical_checker_sha256=digest(session_binary),model_session_jobs=result['model_session_jobs'])
            require(same_decisions(result,expected) if fast else result==expected,'regenerated geometry or branch verdict differs from captured source')
            if compact:
                from native_generation import unpack
                proof=read(gen.parent/'generation_copy.json');unpack(gen,proof['files'])
            files=sorted(p for p in gen.rglob('*') if p.is_file());archive=out/(label+'.tar')
            t=time.monotonic()
            with tarfile.open(archive,'x',format=tarfile.GNU_FORMAT) as tar:
                for p in files:tar.add(p,arcname=p.relative_to(gen),recursive=False)
            archival=time.monotonic()-t
            with tarfile.open(archive,'r') as tar:
                require(len(tar.getmembers())==len(files) and all(tar.extractfile(str(p.relative_to(gen))).read()==p.read_bytes()
                        for p in files),'archive readback differs')
            rows.append(dict(location=label,generation_s=elapsed,archive_s=archival,files=len(files),
                bytes=sum(p.stat().st_size for p in files),archive_sha256=digest(archive),identical_decisions=True))
    report=dict(source_sha256=digest(root/'result.json'),worst_case_proved=False,fast_sections=fast,
                session_checker=digest(session_binary) if session_binary else None,records=rows)
    atomic(out/'result.json',report);print(report)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--persist',action='store_true',help='time native generation plus exact copies and readback on the mounted run directory')
    p.add_argument('--compact',action='store_true',help='persist and verify all members in one archive, materializing online inputs')
    p.add_argument('--fast-sections',action='store_true')
    p.add_argument('--session-binary',type=Path)
    a=p.parse_args();run(a.source.resolve(),a.out.resolve(),a.persist or a.compact,a.compact,a.fast_sections,
                        a.session_binary.resolve() if a.session_binary else None)

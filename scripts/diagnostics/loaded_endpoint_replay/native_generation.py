"""Stage fresh branch generation on the Linux filesystem; keep a verified durable copy before use."""
from hashlib import sha256
from io import BytesIO
from pathlib import Path
import shutil
import tarfile
from tempfile import mkdtemp
import time
from panda_manipulation.resumable_experiment import atomic


def unpack(out,expected,selected=None):
    archive=out.parent/'generation.tar'
    with tarfile.open(archive,'r') as tar:
        files=tar.getmembers()
        if len(files)!=len(expected) or {f.name for f in files}!=set(expected):raise ValueError('archive inventory differs')
        for f in files:
            if not f.isreg() or Path(f.name).is_absolute() or '..' in Path(f.name).parts:raise ValueError('unexpected archive member')
            data=tar.extractfile(f).read()
            if sha256(data).hexdigest()!=expected[f.name]:raise ValueError('archive content differs')
            if selected is not None and f.name not in selected:continue
            dest=out/f.name
            if not dest.resolve().is_relative_to(out.resolve()):raise ValueError('destination escapes workspace')
            dest.parent.mkdir(parents=True,exist_ok=True)
            if not dest.exists():
                with dest.open('xb') as stream:stream.write(data)
            if dest.read_bytes()!=data:raise ValueError('materialized content differs')
        if selected is not None and set(selected)-expected.keys():raise ValueError('missing live member')


def generate(out,producer,*,compact=False):
    """Never reuse a generated branch. Leave the unique scratch directory on persistence failure."""
    if out.exists() or not out.parent.is_dir():raise ValueError('fresh generation destination required')
    scratch=Path(mkdtemp(prefix='panda-fresh-generation-',dir='/tmp')).resolve()
    if scratch.parent!=Path('/tmp').resolve() or not scratch.name.startswith('panda-fresh-generation-'):
        raise ValueError('unexpected native scratch root')
    local=scratch/'generated'
    atomic(out.parent/'generation_scratch.json',dict(path=str(scratch),destination=out.name))
    started=time.monotonic();complete=False
    try:
        result=producer(local);complete=True
    finally:
        ended=time.monotonic();hashes={}
        if local.exists():
            out.mkdir()
        if local.exists() and compact:
            archive=out.parent/'generation.tar'
            with tarfile.open(archive,'x',format=tarfile.GNU_FORMAT) as tar:
                for p in sorted(local.rglob('*')):
                    if p.is_symlink():raise ValueError('unexpected linked generator output')
                    if p.is_dir():continue
                    rel=p.relative_to(local).as_posix();data=p.read_bytes();hashes[rel]=sha256(data).hexdigest()
                    info=tarfile.TarInfo(rel);info.size=len(data)
                    tar.addfile(info,BytesIO(data))
            hot=set()
            if complete:
                pick,release=result['cases']['45']['local_pair']
                hot={'matched_params.yaml','result.json','outside_45/scene-1.cdr',f'outside_45/{pick}.cdr',
                     f'outside_45/sections-{pick}/1-80.cdr',f'outside_45/{release}.cdr'}
            unpack(out,hashes,hot)
        elif local.exists():
            for p in sorted(local.rglob('*')):
                rel=p.relative_to(local);dest=out/rel
                if p.is_symlink():raise ValueError('unexpected linked generator output')
                if p.is_dir():dest.mkdir();continue
                data=p.read_bytes();key=sha256(data).hexdigest()
                with dest.open('xb') as stream:stream.write(data)
                if sha256(dest.read_bytes()).hexdigest()!=key:raise ValueError('generated evidence copy differs')
                hashes[str(rel)]=key
        atomic(out.parent/'generation_copy.json',dict(generated=complete,files=hashes,compact=compact,
            generation_s=ended-started,copy_and_verify_s=time.monotonic()-ended,source_reused=False))
        shutil.rmtree(scratch)
    return result

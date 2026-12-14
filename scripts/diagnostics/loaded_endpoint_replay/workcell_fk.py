"""Load the FK provider recorded for a run; an installed profile never falls back to an archive."""
from functools import lru_cache
from hashlib import sha256
from importlib import import_module, util
from pathlib import Path


@lru_cache(maxsize=1)
def _archived(path):
    spec=util.spec_from_file_location('historical_panda.endpoint_fk',path)
    mod=util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def installed():
    from ament_index_python.packages import get_package_prefix
    mod=import_module('panda_manipulation_cpp.endpoint_fk')
    prefix=Path(get_package_prefix('panda_manipulation_cpp'))
    if not Path(mod.__file__).absolute().is_relative_to(prefix.absolute()):
        raise ValueError('Panda FK extension is not from the active installation')
    return mod


def module_for(record):
    policy=record.get('fk_provider','archived')
    if policy=='installed':
        mod=installed();lib=Path(mod.__file__)
    elif policy=='archived':
        folder=Path(__file__).resolve().parents[3]/'artifacts/runs/coupled_clearance_fk_20261118'
        lib,=folder.glob('endpoint_fk*.so')
        mod=None
    else:raise ValueError('unknown Panda FK provider')
    if sha256(lib.read_bytes()).hexdigest()!=record['fk_sha256']:raise ValueError('Panda FK binary differs from capture')
    return mod if mod is not None else _archived(lib)

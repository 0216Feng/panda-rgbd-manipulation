"""Read-only raster worker evidence for a single owned native Gazebo process."""
import re

STOCK='stock'
EIGHT='llvmpipe_workers_8'
PROFILES=(STOCK,EIGHT)
OVERRIDES=(b'LP_NUM_THREADS',b'GALLIUM_DRIVER',b'MESA_D3D12_DEFAULT_ADAPTER_NAME',
           b'MESA_LOADER_DRIVER_OVERRIDE',b'LIBGL_ALWAYS_SOFTWARE',b'LIBGL_ALWAYS_INDIRECT')
NAMES={f'llvmpipe-{n}' for n in range(8)}


def observe(base):
    from .sensor_runtime import SensorRuntimePending
    source=(base/'environ').read_bytes().split(b'\0')
    settings=[row.decode() for row in source if row.split(b'=',1)[0] in OVERRIDES]
    if settings!=['LP_NUM_THREADS=8']:
        raise ValueError('owned SDK render environment is not the isolated eight-worker setting')
    threads={}
    for child in (base/'task').iterdir():
        if not child.name.isdecimal():continue
        try:name=(child/'comm').read_text().strip()
        except FileNotFoundError:continue
        if re.fullmatch(r'llvmpipe-\d+',name):threads[child.name]=name
    if len(set(threads.values()))<len(threads) or set(threads.values())-NAMES:
        raise ValueError('unexpected SDK llvmpipe raster workers')
    if set(threads.values())!=NAMES:
        raise SensorRuntimePending('owned SDK raster workers not ready')
    return dict(profile=EIGHT,sdk_pid=int(base.name),environment=settings,threads=threads,read_only=True)


def verify(evidence,pid):
    if (not isinstance(evidence,dict) or set(evidence)!={'profile','sdk_pid','environment','threads','read_only'}
            or evidence['profile']!=EIGHT or type(evidence['sdk_pid']) is not int or evidence['sdk_pid']!=pid
            or type(pid) is not int or pid<=0 or evidence['environment']!=['LP_NUM_THREADS=8']
            or evidence['read_only'] is not True):
        raise ValueError('owned SDK raster worker evidence missing or inconsistent')
    threads=evidence['threads']
    if (not isinstance(threads,dict) or len(threads)!=8
            or any(not re.fullmatch(r'[1-9]\d*',tid) for tid in threads)
            or set(threads.values())!=NAMES):
        raise ValueError('eight actual llvmpipe workers were not verified')

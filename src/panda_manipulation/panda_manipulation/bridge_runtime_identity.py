"""Separate executable and library identities for same-version bridge overlays."""
from hashlib import sha256
from pathlib import Path
import subprocess


def bridge_files(prefix=None,*,resolve_libraries=None):
    if prefix is None:
        from ament_index_python import get_package_prefix
        prefix=get_package_prefix('ros_gz_bridge')
    prefix=Path(prefix).resolve(strict=True)
    exe=(prefix/'lib/ros_gz_bridge/parameter_bridge').resolve(strict=True)
    lib=(prefix/'lib/libros_gz_bridge.so').resolve(strict=True)
    loader=resolve_libraries or (lambda p:subprocess.check_output(['/usr/bin/ldd',str(p)],text=True,timeout=10))
    candidates=[]
    for line in loader(exe).splitlines():
        fields=line.split()
        if fields and fields[0]=='libros_gz_bridge.so':
            if len(fields)<3 or fields[1]!='=>' or not Path(fields[2]).is_absolute():
                raise ValueError('bridge library resolution unavailable')
            candidates.append(Path(fields[2]).resolve(strict=True))
    if candidates!=[lib]:
        raise ValueError('selected bridge executable would load a different library prefix')
    return dict(policy='ros_gz_bridge_binary_and_library_v1',
                executable_sha256=sha256(exe.read_bytes()).hexdigest(),library_sha256=sha256(lib.read_bytes()).hexdigest())

import pytest
from panda_manipulation.bridge_runtime_identity import bridge_files


def installed(root,exe=b'exe',lib=b'library'):
    (root/'lib/ros_gz_bridge').mkdir(parents=True)
    (root/'lib/ros_gz_bridge/parameter_bridge').write_bytes(exe)
    p=root/'lib/libros_gz_bridge.so';p.write_bytes(lib)
    return p


def test_identical_executable_with_different_library_is_distinct(tmp_path):
    base=installed(tmp_path/'base')
    patch=installed(tmp_path/'patch',lib=b'corrected library')
    identity=lambda p:bridge_files(p.parents[1],resolve_libraries=lambda _:f'libros_gz_bridge.so => {p} (0x1)')
    original,candidate=identity(base),identity(patch)
    assert original['executable_sha256']==candidate['executable_sha256']
    assert original['library_sha256']!=candidate['library_sha256']


@pytest.mark.parametrize('fault',['wrong','missing','ambiguous','unresolved'])
def test_refuse_mixed_or_unavailable_loader_binding(tmp_path,fault):
    base=installed(tmp_path/'base')
    patch=installed(tmp_path/'patch',lib=b'corrected library')
    line=lambda p:f'libros_gz_bridge.so => {p} (0x1)'
    output=dict(wrong=line(base),missing='',ambiguous=line(patch)+'\n'+line(base),
                unresolved='libros_gz_bridge.so => not found')[fault]
    with pytest.raises(ValueError,match='bridge'):
        bridge_files(patch.parents[1],resolve_libraries=lambda _:output)

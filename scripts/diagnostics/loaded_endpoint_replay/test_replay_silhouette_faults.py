import numpy as np
import pytest

pytest.importorskip('cv2')

from audit_overhead_reference import digest
from replay_silhouette_faults import change_cloud


def test_cloud_injection_keeps_original_payload_and_hash(tmp_path):
    source, target = tmp_path/'original',tmp_path/'mutated'
    source.mkdir()
    target.mkdir()
    points = np.array([[.54,.1,.08], [.53,.1,.08]])
    path = source/'points.npy'
    np.save(path,points,allow_pickle=False)
    original = [dict(selected_points=path.name,selected_sha256=digest(path))]
    shifted = change_cloud(source,target,original,np.array([0.,.006,0.]))
    assert original[0]['selected_sha256'] == digest(path)
    assert shifted[0]['selected_sha256'] == digest(target/path.name)
    assert original[0]['selected_sha256'] != shifted[0]['selected_sha256']
    np.testing.assert_array_equal(np.load(path,allow_pickle=False),points)
    np.testing.assert_allclose(np.load(target/path.name,allow_pickle=False),points+[0.,.006,0.])
    original[0]['selected_sha256'] = 'bad hash'
    with pytest.raises(ValueError,match='source cloud digest differs'):
        change_cloud(source,target,original,np.zeros(3))

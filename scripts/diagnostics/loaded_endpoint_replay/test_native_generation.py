from pathlib import Path
import json
import pytest
from native_generation import generate
from measured_redundant_descent import guided_seed,edge_ok
import numpy as np


@pytest.mark.parametrize('fail',[False,True])
def test_fresh_scratch_retains_complete_or_partial_artifacts(tmp_path,fail):
    def callback(root):
        root.mkdir();sub=root/'stage';sub.mkdir();(sub/'0.cdr').write_bytes(b'abc')
        if fail:raise ValueError('diagnostic refused')
        return 42
    dest=tmp_path/'generated'
    if fail:
        with pytest.raises(ValueError,match='diagnostic refused'):generate(dest,callback)
    else:assert generate(dest,callback)==42
    assert (dest/'stage/0.cdr').read_bytes()==b'abc'
    report=json.loads((tmp_path/'generation_copy.json').read_text())
    assert report['generated']==(not fail) and list(report['files'])==['stage/0.cdr']
    assert not Path(json.loads((tmp_path/'generation_scratch.json').read_text())['path']).exists()
    with pytest.raises(ValueError):generate(dest,callback)


def test_guidance_is_bounded_and_collision_or_error_stays_refused():
    assert np.max(abs(guided_seed(np.zeros(7),np.ones(7),1)))==pytest.approx(.012)
    edge=dict(collision_samples=0,clearance_m=.005,position_error_m=0.,rotation_error_rad=1e-5)
    assert edge_ok(edge)
    for fault in (dict(collision_samples=1),dict(clearance_m=.00499),dict(rotation_error_rad=.000011)):
        assert not edge_ok({**edge,**fault})


def test_partial_bundle_restores_and_rejects_changed_destination(tmp_path):
    from native_generation import unpack
    dest=tmp_path/'generated'
    def fail(root):
        root.mkdir();(root/'refused').write_bytes(b'evidence');raise ValueError('refusal')
    with pytest.raises(ValueError,match='refusal'):generate(dest,fail,compact=True)
    hashes=json.loads((tmp_path/'generation_copy.json').read_text())['files']
    assert list(dest.iterdir())==[]
    unpack(dest,hashes);assert (dest/'refused').read_bytes()==b'evidence'
    (dest/'refused').write_bytes(b'changed')
    with pytest.raises(ValueError,match='differs'):unpack(dest,hashes)

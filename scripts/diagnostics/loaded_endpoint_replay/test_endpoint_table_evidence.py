import numpy as np
import pytest
from endpoint_table_evidence import contrast,table_palette


def test_visible_table_excludes_false_shifts_but_unknown_occluder_does_not():
    full=np.zeros((60,60),np.uint8);full[20:40,20:40]=255
    partial=full.copy();partial[20:25,:]=0
    matrix=.0009*np.eye(2)
    r=contrast(full,partial,full==0,matrix)
    assert r['silhouette_only']['state']=='ambiguous' and r['with_background']['state']=='below'
    assert [0,0] in r['surviving_uv']
    assert contrast(full,partial,np.zeros_like(full,bool),matrix)['with_background']['state']=='ambiguous'
    moved=np.zeros_like(partial);moved[:,5:]=partial[:,:-5]
    moved_table=np.ones_like(full,bool);moved_table[:,5:]=(full[:,:-5]==0)
    assert contrast(full,moved,moved_table,matrix)['with_background']['state']=='above'


def test_unknown_surface_not_promoted_to_table():
    image=np.full((64,64,3),120,np.uint8);mask=np.zeros((64,64),np.uint8);mask[20:40,20:40]=255
    with pytest.raises(ValueError):table_palette(image,mask)

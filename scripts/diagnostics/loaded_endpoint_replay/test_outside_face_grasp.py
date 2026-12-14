import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from panda_manipulation.geometry import PoseSpec,Quaternion,Vector3
from outside_face_grasp import outside_hand


@pytest.mark.parametrize('elevation',[0,45])
@pytest.mark.parametrize('depth',[.115,.119])
def test_same_rigid_grasp_preserves_both_objects_and_closing_faces(elevation,depth):
    orientations=[];offsets=[]
    for xyz in ((.539,.097,.04055),(.5,-.3,.041)):
        box=PoseSpec('panda_link0',Vector3(*xyz),Quaternion(0.,0.,0.,1.))
        hand=outside_hand(box,[0.,0.,depth],elevation)
        rot=Rotation.from_quat([getattr(hand.orientation,k) for k in 'xyzw'])
        origin=np.array([getattr(hand.position,k) for k in 'xyz'])
        np.testing.assert_allclose(origin+rot.apply([0.,0.,depth]),xyz,atol=1e-12)
        np.testing.assert_allclose(rot.apply([0,1,0]),[0,-1,0],atol=1e-12)
        assert origin[0]>xyz[0]
        assert abs(origin[2]-xyz[2]-depth*np.sin(np.deg2rad(elevation)))<1e-12
        orientations.append(rot);offsets.append(origin-np.array(xyz))
    assert (orientations[1]*orientations[0].inv()).magnitude()<1e-12
    np.testing.assert_allclose(offsets[0],offsets[1],atol=1e-12)

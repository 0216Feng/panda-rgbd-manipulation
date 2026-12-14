import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from posture_branch import trace


class LinearArm:
    def pose(self, q):
        return [*q[:3], *Rotation.from_rotvec(q[3:6]).as_quat()]


@pytest.mark.parametrize('direction', [-1, 1])
def test_only_redundant_joint_moves(direction):
    arm=LinearArm()
    seed=np.zeros(7)
    low, high=-np.ones(7)*.25, np.ones(7)*.25
    rows,stop=trace(arm,np.array(arm.pose(seed)),seed,low,high,direction)
    assert stop=='joint_bound'
    assert np.allclose(np.array(rows)[:,:6],0)
    assert np.allclose(np.array(rows)[:,6],direction*np.array([.08,.16,.24]))
    with pytest.raises(ValueError):
        trace(arm,np.array(arm.pose(seed)),high,low,high,direction)


def test_singularity_is_not_a_solution_branch():
    class ConstantArm(LinearArm):
        def pose(self, q):
            return super().pose(np.zeros(7))
    arm=ConstantArm()
    assert trace(arm,np.array(arm.pose(np.zeros(7))),np.zeros(7),-np.ones(7),np.ones(7),1)==([], 'rank_loss')

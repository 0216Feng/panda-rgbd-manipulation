"""Registered pick geometry: rotate about the stock pad midpoint, retaining the axial palm margin."""
import numpy as np
from scipy.spatial.transform import Rotation
from .stock_pinch_support import support,palm_clearance


def tilted_hand(hand,center):
    """Arguments and result are xyz+xyzw in the upright box's base frame (center is xyz)."""
    hand=np.asarray(hand,dtype=float);center=np.asarray(center,dtype=float)
    if hand.shape!=(7,) or center.shape!=(3,) or not np.isfinite(np.r_[center,hand]).all() or abs(np.linalg.norm(hand[3:])-1)>1e-8:
        raise ValueError('expected finite stock hand pose and box center')
    r=Rotation.from_quat(hand[3:]);tip=np.array([0.,0.,.0584+support()['first_contact_finger_xyz_m'][2]])
    tilt=Rotation.from_euler('y',-5.,degrees=True)
    new=tilt*r;xyz=hand[:3]+r.apply(tip)-new.apply(tip)
    in_hand=new.inv().apply(center-xyz)
    extent=np.abs(new.inv().as_matrix()[2])@[.025,.025,.04]
    extra=max(0.,.00501+palm_clearance()['palm_axial_support_m']+extent-in_hand[2])
    return np.r_[xyz-new.apply([0.,0.,extra]),new.as_quat()]

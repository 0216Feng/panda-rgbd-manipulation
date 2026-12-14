from copy import deepcopy
from itertools import product
import pytest
from audit_fresh_outside_chain import ARM,offset_vectors


def records():
    def item(n=None,d=0.):return dict(joint=n,delta_rad=d,clearance_m=.005,collision=False,passed=True)
    return [item()]+[item(n,d) for n in ARM for d in (-.001,.001)]+[
        dict(item(),joint_offsets_rad=list(v)) for v in product((-.001,.001),repeat=7)]


@pytest.mark.parametrize('damage',[None,'missing','duplicate','sign','larger','bad_axis','promotion','nan'])
def test_finite_perturbation_set(damage):
    rows=records()
    if damage=='missing':rows.pop()
    if damage=='duplicate':rows[-1]=deepcopy(rows[-2])
    if damage=='sign':rows[1]['delta_rad']=.001
    if damage=='larger':rows[-1]['joint_offsets_rad'][2]=.002
    if damage=='bad_axis':rows[7]['joint']='panda_joint7'
    if damage=='promotion':rows[1]['clearance_m']=.0049
    if damage=='nan':rows[2]['clearance_m']=float('nan')
    if damage:
        with pytest.raises((RuntimeError,ValueError)):offset_vectors(rows,True)
    else:
        assert len(set(offset_vectors(rows,True)))==143
        assert len(set(offset_vectors(rows[:15],False)))==15

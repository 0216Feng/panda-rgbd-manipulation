import numpy as np
import pytest
from scipy.sparse import csr_matrix
from localize_projection_refusal import conflict,necessary_rates


def test_real_worker_infeasibility_localizes_without_relaxing_online_solver():
    from moveit_msgs.msg import RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from localize_projection_refusal import analyze_trajectory,worker
    traj=RobotTrajectory()
    traj.joint_trajectory.joint_names=worker.ARM
    for i,ns in enumerate((0,20_000_001,40_000_002,52_301_238)):
        p=JointTrajectoryPoint(positions=[i*.01]*7,velocities=[.02 if i in (1,2) else 0.]*7,accelerations=[.1]*7)
        worker.set_time(p,ns)
        traj.joint_trajectory.points.append(p)
    with pytest.raises(ValueError,match='infeasible at every allowed margin') as denied:
        worker.project(traj,calibrated_rest=True)
    reason='transfer spline worker refused: ValueError: '+str(denied.value)
    report=analyze_trajectory(traj,reason)
    last=report['profiles'][-1]
    assert last['necessary_rates']['velocity']['ratio']>1.
    assert last['local_conflict']['knot_interval']==[0,1]
    assert report['controller_commands']==0


def test_divided_differences_on_nonuniform_cubic():
    t=np.array([0,.03,.08,.25,.5])
    rates=necessary_rates(np.rint(t*1e9).astype(int),2*t**3,[2,4,10])
    assert rates['jerk']['minimum_peak']==pytest.approx(12)
    assert rates['jerk']['ratio']==pytest.approx(1.2)
    with pytest.raises(ValueError):necessary_rates([0,1,1,2],t[:4],[2,4,10])


def test_two_adjacent_segments_conflict_but_each_is_feasible():
    # Segment 1 requires x<=0, segment 2 x>=1; the others only require x<=2.
    p=dict(matrix=csr_matrix([[1.],[1.],[-1.],[1.]]),rhs=np.array([2.,0.,-1.,2.]),
           cost=np.array([0.]),bounds=[(-3.,3.)],positions=np.arange(4),
           labels=np.array(['velocity','geometry','jerk','velocity']))
    r=conflict(p,4)
    assert r['knot_interval']==[1,3]
    assert r['feasible_if_omitted']==dict(geometry=True,velocity=False,acceleration=False,jerk=True,change=False)

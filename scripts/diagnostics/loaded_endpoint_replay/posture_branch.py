"""Trace the local 7-DoF IK branch at a fixed hand pose, not a robot trajectory."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def trace(fk, goal, seed, lower, upper, direction, *, step=0.08, limit=100):
    target = Rotation.from_quat(goal[3:])

    def error(q):
        pose = fk.pose(q)
        return np.r_[pose[:3] - goal[:3], (target.inv() * Rotation.from_quat(pose[3:])).as_rotvec()]

    q = np.array(seed, dtype=float)
    if direction not in (-1, 1) or np.max(np.abs(error(q))) > 1e-5:
        raise ValueError('expected a pose-valid seed and signed branch direction')
    rows, previous = [], None
    for _ in range(limit):
        h = 1e-5
        jac = np.column_stack([(error(q + d) - error(q - d))/(2*h) for d in np.eye(7)*h])
        _, singular, vt = np.linalg.svd(jac, full_matrices=True)
        if singular[-1] < 1e-5:
            return rows, 'rank_loss'
        tangent = vt[-1]
        if previous is None:
            tangent *= direction * np.sign(tangent[np.argmax(np.abs(tangent))])
        elif np.dot(previous, tangent) < 0:
            tangent *= -1
        predictor = q + step*tangent
        if np.any(predictor <= lower) or np.any(predictor >= upper):
            return rows, 'joint_bound'
        def constraint(x):
            return np.r_[error(x), np.dot(tangent, x-predictor)]
        res = least_squares(constraint, predictor, bounds=(lower, upper), max_nfev=40,
                            xtol=1e-12, ftol=1e-12, gtol=1e-12)
        if np.max(np.abs(constraint(res.x))) > 1e-7 or np.linalg.norm(res.x-q) > 1.5*step:
            return rows, 'correction_refused'
        q, previous = res.x, tangent
        rows.append(q.tolist())
        if len(rows) > 3 and np.linalg.norm(q-seed) < 0.5*step:
            return rows, 'closed_loop'
    return rows, 'step_budget'

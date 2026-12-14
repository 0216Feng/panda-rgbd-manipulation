"""Project one fresh fixed-knot transfer; invoked as a bounded subprocess."""
from copy import deepcopy
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.msg import RobotTrajectory
from rclpy.serialization import deserialize_message, serialize_message
from scipy.optimize import linprog
from scipy.sparse import coo_matrix

from .carry_time_law import ARM, geometry_digest, set_time, trajectory_inputs
from .transfer_spline_projection import SEARCH_MARKER, STRETCH_PROFILES_MILLI, calibrated_rest_seed

TAIL_RATE = .05
TAIL_WINDOW = (.70, .90)
MAX_NORMALIZED_KNOT_CHANGE = .45
POSITION_DIFFERENCE_LIMIT = 1e-5


def initial_timing(original, stretch):
    trajectory = deepcopy(original)
    _, times = trajectory_inputs(original)
    for ns, point in zip(times, trajectory.joint_trajectory.points):
        set_time(point, round(ns * stretch))
        point.velocities = [v / stretch for v in point.velocities]
        point.accelerations = [a / stretch**2 for a in point.accelerations]
    return tail_schedule(trajectory, *TAIL_WINDOW)


def subdivide(control, depth):
    if depth == 0:
        return control
    left, right, row = [control[:, 0, :]], [control[:, -1, :]], control
    for _ in range(control.shape[1] - 1):
        row = .5 * (row[:, :-1, :] + row[:, 1:, :])
        left.append(row[:, 0, :])
        right.append(row[:, -1, :])
    return np.concatenate((subdivide(np.stack(left, axis=1), depth - 1),
                           subdivide(np.stack(right[::-1], axis=1), depth - 1)), axis=1)


def solve_joint(path, dt, geometry, index, vcap, acap, jcap, hull_depth):
    n = len(path.points)
    q, nominal_v, nominal_a = (np.array([getattr(point, key)[index] for point in path.points])
                              for key in ('positions', 'velocities', 'accelerations'))
    nominal = np.empty(2 * n)
    nominal[::2], nominal[1::2] = nominal_v / vcap, nominal_a / acap
    offsets = np.zeros((n - 1, 6, 5))
    offsets[:, 1, 1] = dt * vcap / 5.
    offsets[:, 2, 1] = 2. * dt * vcap / 5.
    offsets[:, 2, 2] = dt**2 * acap / 20.
    offsets[:, 3:, 0] = np.diff(q)[:, None]
    offsets[:, 3, 3] = -2. * dt * vcap / 5.
    offsets[:, 3, 4] = dt**2 * acap / 20.
    offsets[:, 4, 3] = -dt * vcap / 5.
    velocity = 5. * np.diff(offsets, axis=1) / dt[:, None, None]
    acceleration = 4. * np.diff(velocity, axis=1) / dt[:, None, None]
    jerk = 3. * np.diff(acceleration, axis=1) / dt[:, None, None]
    difference = offsets.copy()
    difference[:, :, 0] -= geometry[:, :, index]
    row_indices, col_indices, data, bounds = [], [], [], []
    row_count = 0

    def append_affine(block, cap):
        nonlocal row_count
        for sign in (1., -1.):
            scaled = sign * block / cap
            _, controls, _ = scaled.shape
            segments, nodes, variables = np.nonzero(scaled[:, :, 1:])
            row_indices.append(row_count + segments * controls + nodes)
            col_indices.append(2 * segments + variables)
            data.append(scaled[segments, nodes, variables + 1])
            bounds.append((1. - scaled[:, :, 0]).ravel())
            row_count += (n - 1) * controls

    append_affine(difference, POSITION_DIFFERENCE_LIMIT / math.sqrt(7) * .999)
    append_affine(subdivide(velocity, hull_depth), vcap * .9999)
    append_affine(subdivide(acceleration, hull_depth), acap * .9999)
    append_affine(subdivide(jerk, hull_depth), jcap * .9999)
    for sign in (1., -1.):
        # One minimized scalar bounds all changes to normalized knot derivatives.
        rows = row_count + np.arange(2 * n)
        row_indices.extend((rows, rows))
        col_indices.extend((np.arange(2 * n), np.full(2 * n, 2 * n)))
        data.extend((np.full(2 * n, sign), np.full(2 * n, -1.)))
        bounds.append(sign * nominal)
        row_count += 2 * n
    A = coo_matrix((np.concatenate(data), (np.concatenate(row_indices), np.concatenate(col_indices))),
                   shape=(row_count, 2 * n + 1)).tocsc()
    cost = np.zeros(2 * n + 1)
    cost[-1] = 1.
    variable_bounds = [(-1., 1.)] * (2 * n) + [(0., MAX_NORMALIZED_KNOT_CHANGE)]
    for j in (0, 2 * n - 2):
        variable_bounds[j] = (nominal[j], nominal[j])
    result = linprog(cost, A_ub=A, b_ub=np.concatenate(bounds), bounds=variable_bounds,
                     method='highs', options={'time_limit': 4.})
    if not result.success:
        return dict(success=False, solver_status=int(result.status), message=result.message), None
    values = result.x[:-1].reshape(n, 2) * [vcap, acap]
    return dict(success=True, solver_status=int(result.status), iterations=result.nit,
                maximum_normalized_change=float(result.fun)), values

def tail_schedule(trajectory, onset, settled):
    _, times = trajectory_inputs(trajectory)
    horizon = times[-1] * 1e-9
    candidate = deepcopy(trajectory)
    for ns, point in zip(times, candidate.joint_trajectory.points):
        t = ns * 1e-9
        x = t / horizon
        if x <= onset:
            continue
        u = min(1., (x - onset) / (settled - onset))
        rate = 1. + TAIL_RATE * u * u * (3. - 2. * u)
        rate_derivative = TAIL_RATE * 6. * u * (1. - u) / ((settled - onset) * horizon)
        added = TAIL_RATE * horizon * ((settled - onset) * (u**3 - .5 * u**4) + max(0., x - settled))
        set_time(point, ns + round(added * 1e9))
        velocity = list(point.velocities)
        point.velocities = [v / rate for v in velocity]
        point.accelerations = [a / rate**2 - v * rate_derivative / rate**3
                               for v, a in zip(velocity, point.accelerations)]
    trajectory_inputs(candidate)
    assert geometry_digest(candidate) == geometry_digest(trajectory)
    return candidate


def reference_controls(path, times):
    p, v, a = (np.array([getattr(point, key) for point in path.points])
               for key in ('positions', 'velocities', 'accelerations'))
    dt = np.diff(np.array(times, dtype=np.int64)).reshape(-1, 1) * 1e-9
    d = p[1:] - p[:-1]
    return np.stack((np.zeros_like(d), dt * v[:-1] / 5.,
        2. * dt * v[:-1] / 5. + dt**2 * a[:-1] / 20.,
        d - 2. * dt * v[1:] / 5. + dt**2 * a[1:] / 20.,
        d - dt * v[1:] / 5., d), axis=1)


def project(original, *, calibrated_rest=False):
    original_path, original_times = trajectory_inputs(original, check_initial_velocity=not calibrated_rest)
    if len(original_path.points) > 2048:
        raise ValueError('transfer projection waypoint bound exceeded')
    config = Path(get_package_share_directory('moveit_resources_panda_moveit_config')) / 'config/joint_limits.yaml'
    limits = yaml.safe_load(config.read_text())['joint_limits']
    if not all(all(limits[name][field] is True for field in
                   ('has_velocity_limits','has_acceleration_limits','has_jerk_limits')) for name in ARM):
        raise ValueError('transfer projection requires configured Panda joint limits')
    caps = np.array([[limits[name][field] for field in ('max_velocity','max_acceleration','max_jerk')]
                     for name in ARM], dtype=float) * [.03, .03, 1.]
    if not np.all(np.isfinite(caps)) or np.any(caps <= 0.):
        raise ValueError('transfer projection joint limits invalid')
    geometry = reference_controls(original_path, original_times)
    seed=calibrated_rest_seed(original)[0] if calibrated_rest else original
    attempts = []
    for stretch_milli in STRETCH_PROFILES_MILLI:
        candidate = initial_timing(seed, stretch_milli / 1000.)
        path, times = trajectory_inputs(candidate)
        if times[-1] > 40_000_000_000:
            raise ValueError('projected transfer exceeds original simulated duration')
        dt = np.diff(np.array(times, dtype=np.int64)) * 1e-9
        output = []
        infeasible_joint = None
        for i, name in enumerate(ARM):
            record, values = solve_joint(path, dt, geometry, i, *caps[i], 1)
            if values is None:
                if record['solver_status'] != 2:
                    raise ValueError('transfer spline solver refused at ' + name + ': ' + record['message'])
                infeasible_joint = name
                break
            output.append(values)
        attempts.append(dict(stretch_milli=stretch_milli, infeasible_joint=infeasible_joint))
        if infeasible_joint is not None:
            continue
        for i, point in enumerate(path.points):
            point.velocities = [float(values[i, 0]) for values in output]
            point.accelerations = [float(values[i, 1]) for values in output]
        trajectory_inputs(candidate)
        if geometry_digest(candidate) != geometry_digest(original):
            raise ValueError('transfer spline projection changed joint geometry')
        return candidate, dict(stretch_milli=stretch_milli, attempts=attempts)
    raise ValueError('transfer spline projection infeasible at every allowed margin: ' + json.dumps(attempts))


def main():
    if sys.argv[1:] not in ([], ['--calibrated-rest']):
        raise ValueError('unknown transfer projection mode')
    payload = sys.stdin.buffer.read(2_000_001)
    if not payload or len(payload) > 2_000_000:
        raise ValueError('transfer spline projection input exceeds byte bound')
    original = deserialize_message(payload, RobotTrajectory)
    candidate, search = project(original,calibrated_rest=bool(sys.argv[1:]))
    sys.stderr.write(SEARCH_MARKER + json.dumps(search, separators=(',', ':')) + '\n')
    sys.stdout.buffer.write(serialize_message(candidate))


if __name__ == '__main__':
    main()

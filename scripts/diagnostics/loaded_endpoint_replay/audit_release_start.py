"""Recompute nominal clearance admission from recorded FCL output."""
import argparse
from collections import Counter
import json
from math import dist, isfinite
from pathlib import Path

from audit_vertical import digest, read


def audit(base, edge_audit, endpoint_audit):
    plan, result = (read(base / name) for name in ('plan.json', 'result.json'))
    assert plan['edge_audit_sha256'] == digest(edge_audit)
    assert plan['endpoints_sha256'] == digest(endpoint_audit)
    assert plan['minimum_clearance_m'] == .005 and plan['finger_position_m'] == .035
    assert not plan['commands'] and not result['physical_release_verified']
    assert not any(result[k] for k in ('retreat_verified', 'home_verified', 'qualification'))
    ids = read(edge_audit)['nominal_120mm']['accepted']
    original = read(endpoint_audit)
    center = [original['plan']['center']['position'][k] for k in 'xyz']
    assert result['schedule_sha256'] == digest(base / 'schedule.txt')
    assert (base / 'schedule.txt').read_text().splitlines() == [
        f"{ident} {ident.split('-')[0]}" for ident in ids]
    assert result['checker_log_sha256'] == digest(base / 'checker.log')
    rows = {}
    for line in (base / 'checker.log').read_text().splitlines():
        if not line.startswith('RELEASE '):
            continue
        _, name, x, y, z, status, gap, body, obj = line.split()
        pose = [float(v) for v in (x, y, z)]
        assert name not in rows and name in ids and status in ('CLEAR', 'COLLISION')
        assert all(isfinite(v) for v in pose) and dist(pose, center) <= 2e-5
        clearance = None if gap == 'NA' else float(gap)
        assert (clearance is None) == (status == 'COLLISION')
        assert clearance is None or (isfinite(clearance) and clearance >= 0. and 'NA' not in (body, obj))
        row = original['eligible'][name]
        rows[name] = dict(center_xyz_m=pose, yaw_deg=row['yaw_deg'], candidate=row['candidate'],
            collision=status=='COLLISION', minimum_world_clearance_m=clearance,
            closest_pair=[body, obj] if clearance is not None else None,
            accepted=clearance is not None and clearance >= plan['minimum_clearance_m'])
    assert list(rows) == ids and rows == result['rows']
    assert len(rows) == result['checked'] and sum(row['accepted'] for row in rows.values()) == result['accepted']
    return dict(plan=plan, result=result, result_sha256=digest(base / 'result.json'),
                pair_counts=dict(Counter(' / '.join(row['closest_pair']) for row in rows.values()
                                         if row['closest_pair'] is not None)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run', 'edge-audit', 'endpoint-audit', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.run, args.edge_audit, args.endpoint_audit)
    with args.output.open('x') as file:
        json.dump(report, file, indent=2, allow_nan=False)
        file.write('\n')
    print(report['pair_counts'], 'admitted:', report['result']['accepted'])

"""Recompute summaries from immutable sampled-state and edge logs."""
import argparse
from collections import defaultdict
import json
from math import ceil, isfinite
from pathlib import Path

from audit_vertical import audit, digest, joints, read, request


def replay(base, vertical, endpoints):
    evidence = audit(vertical, endpoints)
    plan, result = (read(base / name) for name in ('plan.json', 'result.json'))
    original = plan['exact_input_audit']
    assert original == evidence or (evidence['height_m'] == .05 and 'height_m' not in original
        and original == {k: v for k, v in evidence.items() if k != 'height_m'})
    assert all(digest(vertical / name) == sha for name, sha in plan['scene_sha256'].items())
    assert result['checker_log_sha256'] == digest(base / 'checker.log')
    assert result['schedule_sha256'] == digest(base / 'schedule.txt')
    assert not (result['commands'] or result['continuous_proof'] or result['qualification'])
    steps = round(evidence['height_m']/.001)
    ids = evidence['sampled_clear']
    schedule = [f"{ident}-{i} {ident.split('-')[0]} {ident}-{i+1}" for ident in ids for i in range(steps)]
    assert schedule == (base / 'schedule.txt').read_text().splitlines()
    by_id = defaultdict(list)
    observed = []
    for line in (base / 'checker.log').read_text().splitlines():
        if not line.startswith('EDGE '):
            continue
        _, key, n, collision, pos, rot, clearance, body, obj = line.split()
        ident, _, i = key.rpartition('-')
        i, n, collision = int(i), int(n), int(collision)
        a, b = [joints(request(vertical / f'{ident}-{index}.cdr')) for index in (i, i+1)]
        assert n == max(4, ceil(max(abs(x-y) for x, y in zip(a,b))/.001))+1
        assert 0 <= collision <= n
        gap = None if clearance == 'NA' else float(clearance)
        pos, rot = float(pos), float(rot)
        assert all(isfinite(x) and x >= 0. for x in (pos, rot))
        assert (gap is None) == (collision == n) and (gap is None or isfinite(gap))
        observed.append(key)
        by_id[ident].append((n, collision, pos, rot, gap, [body, obj]))
    assert observed == [row.split()[0] for row in schedule]
    output = {}
    for ident, rows in by_id.items():
        known = [r for r in rows if r[4] is not None]
        close = min(known, key=lambda r: r[4]) if known else None
        output[ident] = dict(samples=sum(r[0] for r in rows), collisions=sum(r[1] for r in rows),
            max_position_error_m=max(r[2] for r in rows), max_rotation_error_rad=max(r[3] for r in rows),
            minimum_world_clearance_m=close[4] if close else None, closest_pair=close[5] if close else None)
    assert output == result['branches'] and result['edges'] == len(schedule)
    assert sum(r['samples'] for r in output.values()) == result['sampled_states']
    accepted = [k for k, r in output.items() if r['collisions'] == 0
        and max(r['max_position_error_m'], r['max_rotation_error_rad']) <= 1e-5]
    return dict(edge_result_sha256=digest(base / 'result.json'), vertical=evidence,
                accepted=accepted, result=result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('endpoints', 'short-vertical', 'short-edges', 'full-vertical', 'full-edges', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    report = {kind: replay(edges, vertical, args.endpoints) for kind, edges, vertical in (
        ('last_50mm', args.short_edges, args.short_vertical), ('nominal_120mm', args.full_edges, args.full_vertical))}
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print({k: dict(checked=r['result']['edges'], accepted=len(r['accepted'])) for k,r in report.items()})

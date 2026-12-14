"""Compare direct Sensors waits to coincident native step/contact gaps."""

import argparse
import csv
import json
from pathlib import Path

if __package__:
    from .gazebo_step_witness.report import load as read_steps
else:
    from gazebo_step_witness.report import load as read_steps

STEP_NS = 1_000_000
GAP_NS = 50_000_000
CAPACITY = 524288
WAIT_NAMES = ('ecm_update', 'render_available')
HEADER = ['iteration', 'sim_ns', 'wait', 'begin_ns', 'locked_ns', 'returned_ns']


def read_waits(path, expected_pid):
    """Require an ordered, complete, single-SDK trace before using any spans."""
    waits = {}
    count = 0
    last = None
    with path.open(newline='') as stream:
        reader = csv.reader(stream)
        if next(reader, None) != HEADER:
            raise ValueError('unexpected Sensors wait header')
        for cells in reader:
            if cells and cells[0] == '#status':
                pid, recorded, rejected = map(int, cells[1:])
                if (pid != expected_pid or pid <= 0 or recorded != count or rejected != 0 or not count
                        or next(reader, None) is not None):
                    raise ValueError('incomplete Sensors wait trace or SDK identity differs')
                return waits
            iteration, sim, kind, before, locked, after = row = tuple(map(int, cells))
            count += 1
            if (count > CAPACITY or iteration <= 0 or sim < 0 or kind not in (0, 1)
                    or not 0 < before <= locked <= after):
                raise ValueError('invalid Sensors wait interval')
            if last is not None:
                old_iteration, old_sim, old_kind, _, _, old_after = last
                if (before < old_after or (sim, kind) <= (old_sim, old_kind)
                        or (sim == old_sim and iteration != old_iteration)
                        or (sim > old_sim and iteration <= old_iteration)):
                    raise ValueError('unordered or overlapping Sensors waits')
            entry = waits.setdefault(sim, {})
            if kind == 1 and 0 not in entry:
                raise ValueError('missing ECM wait before render wait')
            entry[kind] = (iteration, before, locked, after)
            last = row
    raise ValueError('Sensors wait trace did not close')


def intersect(a, b, lo, hi):
    return max(0, min(b, hi) - max(a, lo))


def _coverage(lanes, waits):
    streams = (lanes['world_step'], lanes['gazebo_contact_receipt'], waits)
    return max(map(min, streams)), min(map(max, streams))


def _measure(lanes, waits, edge_floor_ns, earliest_ns, exposure_ns, *, latest_ns=None):
    world, contact = lanes['world_step'], lanes['gazebo_contact_receipt']
    lo, hi = _coverage(lanes, waits)
    lo = max(earliest_ns, lo)
    if latest_ns is not None:
        hi = min(hi, latest_ns)
    if hi - lo < exposure_ns or (hi - lo) % STEP_NS:
        raise ValueError('insufficient matched physics exposure with Sensors waits')

    def check_step(sim):
        w = world.get(sim)
        spans = waits.get(sim)
        if w is None or not spans or 0 not in spans:
            raise ValueError('missing Sensors wait coverage at a matched physics step')
        previous, following = world.get(sim - STEP_NS), world.get(sim + STEP_NS)
        for index, begin, _, end in spans.values():
            # Gazebo runs PostUpdate callbacks concurrently, but joins them before the next iteration.
            if (index != w[0] or (previous and begin < previous[1]) or (following and end > following[1])):
                raise ValueError('Sensors wait does not bind to the native physics iteration')
        return spans

    left = check_step(lo)
    edges = []
    render_wait_steps = int(1 in left)
    for sim in range(lo, hi, STEP_NS):
        following = sim + STEP_NS
        right = check_step(following)
        render_wait_steps += 1 in right
        a, b = world[sim], world[following]
        c, d = contact.get(sim), contact.get(following)
        if b[0] != a[0] + 1 or not c or not d or d[0] != c[0] + 1:
            raise ValueError('unmatched exact adjacent step/contact interval')
        step_ns, contact_ns = b[1] - a[1], d[1] - c[1]
        if step_ns > edge_floor_ns and contact_ns > edge_floor_ns:
            elapsed = {name: dict(mutex_ns=0, condition_ns=0) for name in WAIT_NAMES}
            for spans in (left, right):
                for kind, (_, before, locked, after) in spans.items():
                    value = elapsed[WAIT_NAMES[kind]]
                    value['mutex_ns'] += intersect(before, locked, a[1], b[1])
                    value['condition_ns'] += intersect(locked, after, a[1], b[1])
            total_condition = sum(v['condition_ns'] for v in elapsed.values())
            accounted = total_condition + sum(v['mutex_ns'] for v in elapsed.values())
            if accounted > step_ns:
                raise ValueError('wait occupancy exceeds native interval')
            edges.append(dict(first_sim_ns=sim, following_sim_ns=following, step_ns=step_ns, contact_ns=contact_ns,
                              waits=elapsed, condition_ns=total_condition, remainder_ns=step_ns-accounted))
        left = right
    if not render_wait_steps:
        raise ValueError('no render-available wait visits in matched exposure')
    return dict(begin_sim_ns=lo, end_sim_ns=hi, matched_intervals=(hi-lo)//STEP_NS,
                render_wait_steps=render_wait_steps), edges


def compare(lanes, waits, *, earliest_ns=10_000_000_000, exposure_ns=30_000_000_000):
    scope, edges = _measure(lanes, waits, GAP_NS, earliest_ns, exposure_ns)
    dominated = sum(5*r['condition_ns'] >= 4*r['step_ns'] for r in edges)
    if len(edges) < 5:
        conclusion = 'inconclusive_insufficient_coincident_gaps'
    elif 5*dominated >= 4*len(edges):
        conclusion = 'condition_waits_dominate_in_this_capture'
    else:
        conclusion = 'preregistered_condition_wait_dominance_not_observed'
    return dict(scope, coincident_over_50ms=len(edges),
                condition_dominated_intervals=dominated, edges=edges, conclusion=conclusion, formal_slots=0)


def explore_near_limit(lanes, waits, *, earliest_ns=10_000_000_000, exposure_ns=30_000_000_000):
    scope, edges = _measure(lanes, waits, 40_000_000, earliest_ns, exposure_ns)
    band = [e for e in edges if min(e['step_ns'], e['contact_ns']) <= GAP_NS]
    localized = sum(5*e['waits']['render_available']['condition_ns'] >= 4*e['step_ns'] for e in band)
    return dict(scope, policy='exploratory_coincident_40_to_50ms_v1',
                intervals_in_band=len(band), render_condition_share_at_least_80pct=localized,
                omitted_registered_over_50ms=len(edges)-len(band), formal_slots=0)


def compare_shadow_pair(samples, *, earliest_ns=10_000_000_000, exposure_ns=30_000_000_000, latest_ns=None):
    """Score both SDKs on the same simulated edges; include >50 ms in the >40 ms count."""
    cover = [_coverage(lanes, waits) for lanes, waits in samples]
    lo = max(earliest_ns, *(a for a, _ in cover))
    hi = min(b for _, b in cover)
    if latest_ns is not None:
        hi = min(hi, latest_ns)
    rows = []
    for lanes, waits in samples:
        scope, edges = _measure(lanes, waits, 40_000_000, lo, exposure_ns, latest_ns=hi)
        def over_50(edge):
            return min(edge['step_ns'], edge['contact_ns']) > GAP_NS
        rows.append(dict(scope, coincident_over_40ms=len(edges),
                         coincident_over_50ms=sum(map(over_50, edges)),
                         render_dominated_over_40ms=sum(
                             5*e['waits']['render_available']['condition_ns'] >= 4*e['step_ns'] for e in edges)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--native-trace', type=Path, required=True)
    parser.add_argument('--wait-trace', type=Path, required=True)
    parser.add_argument('--sdk-pid', type=int, required=True)
    parser.add_argument('--explore-near-limit', action='store_true',
                        help='summarize intervals above 40 ms that did not jointly exceed 50 ms; no verdict')
    args = parser.parse_args()
    lanes, _ = read_steps(args.native_trace, args.sdk_pid, monotonic_diagnostic=True)
    scorer = explore_near_limit if args.explore_near_limit else compare
    report = scorer(lanes, read_waits(args.wait_trace, args.sdk_pid))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()

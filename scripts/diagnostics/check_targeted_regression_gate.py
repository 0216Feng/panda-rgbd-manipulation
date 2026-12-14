#!/usr/bin/env python3
"""Check ordered, independently graded regression receipts before expanding a release run."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import re
import sys


POLICY = 'panda_targeted_regression_v1'
STAGES = ('controls', 'screen', 'confirm')
BACKENDS = ('native', 'python')
PAIRS_PER_BATCH = 5


def require(condition, message):
    if not condition:
        raise ValueError(message)


def hex_id(value, size=64):
    return isinstance(value, str) and re.fullmatch(r'[0-9a-f]{' + str(size) + r'}', value) is not None


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def load(path):
    result = json.loads(path.read_bytes())
    require(isinstance(result, dict), f'{path} must contain an object')
    return result


def validate_plan(plan):
    require(plan['policy'] == POLICY and hex_id(plan['source_commit'], 40)
            and hex_id(plan['runtime_sha256']) and hex_id(plan['world_sha256']), 'invalid frozen plan identity')
    checks = plan['checks']
    require(isinstance(checks, dict) and checks and all(
        isinstance(key, str) and re.fullmatch(r'[a-z][a-z0-9_]{0,62}', key) and value in BACKENDS
        for key, value in checks.items()), 'register each known fault with one backend')
    prior = plan['previous_snapshot_ids']
    require(isinstance(prior, list) and all(hex_id(snapshot) for snapshot in prior)
            and len(set(prior)) == len(prior), 'register fingerprints of all excluded historical inputs')
    return checks


def schedule(checks):
    for check in sorted(checks):
        for decision in ('admit', 'refuse'):
            yield 'controls', f'{check}.{decision}', 'control', check, decision
    for batch in STAGES[1:]:
        for index in range(1, PAIRS_PER_BATCH + 1):
            pair = f'{index:02d}'
            yield batch, f'{pair}.source', 'source', pair, None
            order = BACKENDS if index % 2 else BACKENDS[::-1]
            for backend in order:
                yield batch, f'{pair}.{backend}', 'task', pair, backend


def artifact(receipt, directory, seen):
    raw = receipt['raw_artifact']
    relative = Path(raw['path'])
    require(not relative.is_absolute() and '..' not in relative.parts and hex_id(raw['sha256']),
            'invalid raw evidence reference')
    path = (directory / relative).resolve(strict=True)
    require(path.is_relative_to(directory) and path.is_file() and path not in seen
            and digest(path) == raw['sha256'], 'raw evidence missing, reused or changed')
    seen.add(path)


def assess(plan, plan_sha, directory, *, required_stage='confirm'):
    """Return a decision on existing receipts. Never launch, retry, or change a trial verdict."""
    checks = validate_plan(plan)
    require(hex_id(plan_sha) and required_stage in STAGES, 'invalid plan seal or stage')
    directory = Path(directory).resolve()
    tasks = list(schedule(checks))
    files = [directory / stage / f'{slot}.json' for stage, slot, *_ in tasks]
    seen, scopes, snapshots, pairs = set(), set(), set(plan['previous_snapshot_ids']), {}
    passed = {stage: 0 for stage in STAGES}
    for index, (stage, slot, kind, target, option) in enumerate(tasks):
        if STAGES.index(stage) > STAGES.index(required_stage):
            break
        path = files[index]
        if not path.is_file():
            require(not any(later.exists() for later in files[index+1:]), 'later receipt exists before an earlier slot was sealed')
            return dict(state='WAITING', next_receipt=f'{stage}/{slot}.json', verified=passed)
        require(path.resolve(strict=True).is_relative_to(directory), 'receipt escapes its evidence directory')
        row = load(path)
        require(row['source_commit'] == plan['source_commit'] and row['runtime_sha256'] == plan['runtime_sha256']
                and row['plan_sha256'] == plan_sha and row['slot'] == slot and row['kind'] == kind
                and row['batch'] == stage and type(row['attempt']) is int and row['attempt'] == 1,
                f'foreign or replaced receipt: {stage}/{slot}')
        require(row['independently_verified'] is True and type(row['passed']) is bool,
                f'incomplete independent verdict: {stage}/{slot}')
        artifact(row, directory, seen)
        if row['passed'] is False:
            require(not any(later.exists() for later in files[index+1:]), 'later receipt exists after a failed slot')
            return dict(state='REFUSED', failed_receipt=f'{stage}/{slot}.json', verified=passed)
        if kind in ('source', 'task'):
            scope = row['collector_scope_id']
            require(hex_id(scope, 32) and scope not in scopes and row['collector_empty_verified'] is True,
                    'collector scope was reused or was not independently closed')
            scopes.add(scope)
        if kind == 'control':
            require(row['check'] == target and row['backend'] == checks[target] and row['decision'] == option
                    and row['branch_observed'] is True and type(row['motion_commands']) is int
                    and row['motion_commands'] == 0, 'controlled fixture did not exercise its declared no-motion result')
        elif kind == 'source':
            snapshot = row['snapshot_id']
            require(hex_id(snapshot) and snapshot not in snapshots and row['fresh_world'] is True
                    and row['world_sha256'] == plan['world_sha256'], 'source was reused or used a different scene')
            snapshots.add(snapshot)
            pairs[stage, target] = snapshot
        else:
            expected = sorted(key for key, backend in checks.items() if backend == option)
            require(row['backend'] == option and row['snapshot_id'] == pairs[stage, target]
                    and row['world_sha256'] == plan['world_sha256'] and row['fresh_world'] is True
                    and row['integrity_verified'] is True and row['controller_failure'] is False
                    and row['physical_lift_placement_verified'] is True
                    and row['measured_home_verified'] is True and row['strict_shutdown_verified'] is True
                    and sorted(row['observed_checks']) == expected,
                    'physical task did not independently verify all relevant stages and the same input')
        passed[stage] += 1
    return dict(state='RECEIPTS_VERIFIED', required_stage=required_stage, verified=passed,
                qualification_slots_credited=0, formal_slots_credited=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--plan-sha256', required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--require', choices=STAGES, default='confirm')
    args = parser.parse_args()
    try:
        require(digest(args.plan) == args.plan_sha256, 'registered plan bytes changed')
        result = assess(load(args.plan), args.plan_sha256, args.evidence, required_stage=args.require)
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.exit(2, f'REFUSED: {error}\n')
    print(json.dumps(result, sort_keys=True, allow_nan=False))
    return {'RECEIPTS_VERIFIED': 0, 'REFUSED': 2, 'WAITING': 3}[result['state']]


if __name__ == '__main__':
    sys.exit(main())

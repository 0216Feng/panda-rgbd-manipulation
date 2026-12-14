#!/usr/bin/env python3
"""Freeze actual Panda relative hand/box collision evidence, not task success."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess

from run_conditioning_single_copy import read_build_profile
from run_gazebo_physics_benchmark import benchmark_source_manifest

ROOT = Path(__file__).resolve().parents[1]
PREFIX = 'PRECLOSE_GEOMETRY_RESULT '
FINGERS = frozenset(('panda_leftfinger', 'panda_rightfinger'))
SCRIPT_INPUTS = ('scripts/run_preclose_geometry_audit.py', 'scripts/run_conditioning_single_copy.py',
                 'scripts/run_gazebo_physics_benchmark.py')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git(*args):
    return subprocess.check_output(['git', '-c', f'safe.directory={ROOT}', *args], cwd=ROOT, text=True).strip()


def source_snapshot():
    source = benchmark_source_manifest()
    source['files'].update({path: digest(ROOT / path) for path in SCRIPT_INPUTS})
    source['sha256'] = hashlib.sha256(b''.join(
        path.encode() + b'\0' + value.encode() + b'\n' for path, value in sorted(source['files'].items()))).hexdigest()
    return dict(git_commit=git('rev-parse', 'HEAD'), dirty=bool(git('status', '--porcelain')), **source)


def summarize(payload, expected_ids):
    expected = {(name, finger, phase) for name in expected_ids for finger in (0.035, 0.04)
                for phase in ('READY_WORLD', 'APPROACH_WORLD')}
    observed, errors, lookup = set(), [], {}
    if (payload.get('schema_version') != 1 or payload.get('scope') != 'isolated_relative_hand_object_geometry'
            or payload.get('controller_execution') is not False or payload.get('physics_verified') is not False
            or payload.get('model_frame') != 'world' or payload.get('box_dimensions_m') != [0.05, 0.05, 0.08]
            or payload.get('contact_limit') != 64):
        errors.append('audit scope or fixed geometry differs')
    for row in payload.get('rows', []):
        key = (row.get('candidate_id'), row.get('finger_position_m'), row.get('phase'))
        if key in observed or key not in expected:
            errors.append('duplicate or undeclared geometry row')
        observed.add(key)
        contacts = row.get('contacts', [])
        if (row.get('source_unchanged') is not True or type(row.get('collision')) is not bool
                or type(row.get('contact_count')) is not int or not 0 <= row['contact_count'] < 64
                or row['contact_count'] != len(contacts)
                or row.get('measured_fixture_fingers_m') != [key[1], key[1]]):
            errors.append('malformed, truncated or mutated fixture row')
        fingers, depths = set(), []
        for contact in contacts:
            pair = {contact.get('body1'), contact.get('body2')}
            depth = contact.get('depth_m')
            if (None in pair or len(pair) != 2 or type(depth) not in (int, float)
                    or not math.isfinite(depth) or depth < 0):
                errors.append('malformed collision contact')
                continue
            if 'target_cube' in pair:
                fingers.update(pair & FINGERS)
                if pair & FINGERS:
                    depths.append(depth)
        if bool(contacts) != row.get('collision'):
            errors.append('collision flag lacks corresponding bounded contacts')
        if key[2] == 'APPROACH_WORLD' and fingers:
            errors.append('allowed finger-target contact leaked into approach collision result')
        lookup[key] = dict(collision=row.get('collision'), fingers=sorted(fingers),
                           max_finger_penetration_m=max(depths, default=0.0))
    if observed != expected or len(payload.get('rows', [])) != len(expected):
        errors.append('incomplete declared geometry matrix')
    comparisons = []
    for name in expected_ids:
        for finger in (0.035, 0.04):
            ready = lookup.get((name, finger, 'READY_WORLD'))
            approach = lookup.get((name, finger, 'APPROACH_WORLD'))
            if ready is not None and approach is not None:
                comparisons.append(dict(candidate_id=name, finger_position_m=finger,
                                        ready=ready, approach=approach,
                                        finger_collision_masked=bool(ready['fingers']) and approach['collision'] is False))
    return dict(schema_version=1, dataset_valid=not errors, evidence_errors=errors, rows=len(observed),
                comparisons=comparisons,
                nominal_open_masked_candidates=sum(r['finger_collision_masked'] for r in comparisons
                                                   if r['finger_position_m'] == 0.035),
                initial_open_masked_candidates=sum(r['finger_collision_masked'] for r in comparisons
                                                   if r['finger_position_m'] == 0.04),
                physical_cause_proven=False, physical_execution_verified=False,
                stable_acceptance_completed=False)


def save(path, value):
    path.write_text(json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + '\n', encoding='utf-8')


def verify(output):
    binding = json.loads((output / 'binding.json').read_text())
    for name, wanted in binding['files'].items():
        if digest(output / name) != wanted:
            raise ValueError(f'capture file digest differs: {name}')
    source = json.loads((output / 'source.json').read_text())
    if source['dirty'] or len(source['git_commit']) != 40:
        raise ValueError('capture did not bind a clean source commit')
    for name, wanted in source['files'].items():
        data = subprocess.check_output(['git', '-c', f'safe.directory={ROOT}', 'show',
                                        f"{source['git_commit']}:{name}"], cwd=ROOT)
        if hashlib.sha256(data).hexdigest() != wanted:
            raise ValueError(f'Git source digest differs: {name}')
    # Expected IDs and transforms are captured inputs, not regenerated using later source.
    inputs = json.loads((output / 'inputs.json').read_text())
    report = json.loads((output / 'result.json').read_text())
    actual = summarize(report, inputs['shared_grasp_ids'])
    if actual != json.loads((output / 'summary.json').read_text()) or not actual['dataset_valid']:
        raise ValueError('capture matrix replay failed')
    return actual


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    output = args.output.resolve()
    if args.verify:
        result = verify(output)
        print(f"Verified {result['rows']} geometry rows and frozen source bindings.")
        return
    from panda_manipulation.shared_grasp_candidates import native_parameters
    source = source_snapshot()
    if source['dirty']:
        raise ValueError('commit source before capturing actual-model geometry evidence')
    output.mkdir(parents=True, exist_ok=False)
    inputs = native_parameters()
    before = read_build_profile(target_names=('preclose_geometry_audit',))
    save(output / 'source.json', source)
    save(output / 'inputs.json', inputs)
    save(output / 'build_profile.json', before)
    command = ['ros2', 'launch', 'panda_manipulation', 'preclose_geometry_audit.launch.py',
               f'model_evidence_file:={output / "model_inputs.json"}']
    with (output / 'launch.log').open('w', encoding='utf-8') as stream:
        completed = subprocess.run(command, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT, timeout=90, check=False)
    text = (output / 'launch.log').read_text()
    reports = [json.loads(line.split(PREFIX, 1)[1]) for line in text.splitlines() if PREFIX in line]
    if completed.returncode or len(reports) != 1 or 'process has finished cleanly' not in text:
        raise ValueError('geometry process did not complete cleanly with one result')
    after = read_build_profile(target_names=('preclose_geometry_audit',))
    if before != after or source != source_snapshot():
        raise ValueError('source or build changed during geometry capture')
    summary = summarize(reports[0], inputs['shared_grasp_ids'])
    save(output / 'result.json', reports[0])
    save(output / 'summary.json', summary)
    save(output / 'binding.json', dict(schema_version=1,
         files={p.name: digest(p) for p in sorted(output.iterdir()) if p.is_file()}))
    verify(output)
    print(f"Captured {summary['rows']} rows: nominal-open masked finger collisions "
          f"{summary['nominal_open_masked_candidates']}/24; initial-open "
          f"{summary['initial_open_masked_candidates']}/24. This is not physical-task evidence.")


if __name__ == '__main__':
    main()

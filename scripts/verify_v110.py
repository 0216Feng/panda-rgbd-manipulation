#!/usr/bin/env python3
"""Validate the public v1.1.0 summaries without reconstructing private ROS runs."""
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'artifacts/baselines/v1.1.0'
RELEASE = ROOT / 'docs/releases'
SOURCE = '581ee26e151f9230a63137922279b957eacbb19e'


def require(valid, description):
    if not valid:
        raise ValueError(description)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def rows(name):
    with (BASE / name).open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def verify():
    inventory = read(BASE/'sha256.json')
    for name, checksum in inventory.items():
        path = (ROOT / name).resolve(strict=True)
        require(path.is_relative_to(ROOT) and digest(path) == checksum, name)
    status = read(RELEASE/'v1.1.0-status.json')
    record = read(RELEASE/'manifests/v1.1.0.json')
    summary = read(BASE/'release_summary.json')
    require(record['version'] == status['version'] == '1.1.0'
            and record['status'] == 'stable' and record['tag'] == 'v1.1.0', 'release metadata')
    packages = list((ROOT/'src').glob('*/package.xml'))
    current = (ROOT/'VERSION').read_text().strip()
    require(len(packages) == 4 and all(ET.parse(p).findtext('version') == current for p in packages),
            'package versions')
    require(summary['validation_source_commit'] == status['latest_physical_source']
            == record['runtime_evidence_commit'] == SOURCE and
            summary['source_boundary_commit'] == status['public_source'] == record['source_boundary_commit'],
            'source boundary')
    require(status['stable_acceptance_completed'] and not status['criteria_changed']
            and [g['id'] for g in status['gates']] == list(range(1, 8)), 'gate inventory')
    for gate in status['gates']:
        require(gate['status'] == 'CLOSED' and not gate['remaining'] and gate['evidence']
                and all(p in inventory for p in gate['evidence']), gate['name'])
    data = rows('tasks.csv')
    by_case = {r['case']: r for r in data}
    pairs = rows('paired.csv')
    require(len(by_case) == len(data) == summary['formal'] == 160 and
            len(pairs) == len({(p['family'], p['scene']) for p in pairs}) == summary['fresh_inputs'] == 80,
            'original denominators')
    require(summary['closed_scopes'] == 240 and summary['qualification'] == 16 and
            summary['replacement_attempts'] == 0, 'admission and scopes')
    observed = set()
    for pair in pairs:
        for backend in ('native', 'python'):
            row = by_case[pair[backend+'_case']]
            require(row['scene'] == pair['scene'] and row['backend'] == backend
                    and row['family'] == pair['family'] and row['attempt'] == '1'
                    and row['passed'] == row['integrity'] == row['shutdown_verified'] == 'True'
                    and row['controller_failure'] == 'False', row['case'])
            observed.add(row['case'])
            if row['family'] == 'stop':
                require(row['stop_state'] == 'SUCCESS' and row['task_state'] == row['physics_state'] == 'FAILED',
                        'interrupted pick must keep its failure')
            else:
                require(row['task_state'] == row['physics_state'] == 'SUCCESS' and
                        row['home_feedback_state'] == 'verified' and pair['initial_conditions_aligned'] == 'True'
                        and pair['configured_placement_goal_matches'] == 'True', 'paired physical outcome')
                for field in ('lift_m', 'placement_error_m', 'final_tilt_deg',
                              'loaded_transfer_guard_min_m', 'loaded_descent_guard_min_m'):
                    require(math.isfinite(float(row[field])), field)
    require(observed == set(by_case), 'unpaired cases')
    for backend in ('native', 'python'):
        subset = [r for r in data if r['backend'] == backend]
        require(Counter(r['family'] for r in subset) == dict(fixed=10,random=30,obstacle=30,stop=10)
                and set(Counter((r['family'],r['stratum']) for r in subset).values()) == {10}, 'strata')
    study = read(BASE/'planning/independent-audit.json')
    plans = rows('planning/measurements.csv')
    require(study['source_commit'] == SOURCE and study['closed_kernel_scopes'] == len(plans) == 90
            and study['binding']['formal_audit_sha256'] == summary['formal_audit_sha256']
            and study['csv_sha256'] == digest(BASE/'planning/measurements.csv')
            and study['summary_sha256'] == digest(BASE/'planning/summary.json'), 'planning replay')
    require([int(r['trial']) for r in plans] == list(range(1,91)) and
            Counter(r['mode'] for r in plans if r['plan_passed'] == 'True') ==
            dict(upstream=24,control=24,objective=17) and
            sum(r['plan_passed'] == 'False' and bool(r['reason']) for r in plans) == 25 and
            all(not r['descriptive_target_met'] for r in study['comparison']), 'negative result')
    controls = read(BASE/'planning/bounded-controls.json')
    require(controls['passed'] and controls['bounded_attempts'] == 4 and
            all(m['criterion_met'] and m['plan_only'] for m in controls['modes']), 'controls')
    fixed = read(BASE/'planning/fixed-scores.json')
    require(fixed['inputs'] == len(fixed['cases']) == 10 and fixed['no_replan'], 'fixed ablation')
    guest = read(BASE/'records/independent-ubuntu.json')
    require(guest['test_cases'] == 8682 and guest['terminal']['source_commit'] == SOURCE and
            guest['terminal']['exit_code'] == 0 and guest['terminal']['completed_independent_build'] and
            guest['terminal']['completed_ros_graph'] and guest['terminal']['completed_empty_world_sdk_exit'],
            'independent verification')
    video = read(BASE/'video.json')
    require(video['source'] == SOURCE and video['sha256'] == digest(ROOT/'docs/assets/demo/v1.1.0-showcase.mp4')
            and video['media']['frames'] == 1516 and video['maximum_frame_gap_s'] <= 1
            and video['measured_home_covered'] and video['review']['workpiece_remains_visible']
            and video['additional_formal_credit'] == 0, 'demo evidence')
    return dict(version='1.1.0',gates=7,paired_inputs=len(pairs),formal_tasks=len(data),
                planning_trials=len(plans),planning_failures=25,scope='public simulation evidence only')


if __name__ == '__main__':
    print(json.dumps(verify(), sort_keys=True))

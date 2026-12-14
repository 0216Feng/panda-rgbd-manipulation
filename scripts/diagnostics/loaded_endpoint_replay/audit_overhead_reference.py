"""Measure archived RGB projection residuals; never publish or apply a correction."""
import argparse
from hashlib import sha256
import json
from math import dist, isfinite
from pathlib import Path
from statistics import median
from xml.etree import ElementTree as ET

from panda_manipulation.controlled_target_snapshot import validate_snapshot
from panda_manipulation.planning_world import collision_world_scene


ESTIMATOR = 'src/panda_manipulation/panda_manipulation/rgbd_target_pose_estimator.py'
LAUNCH = 'src/panda_manipulation/launch/capture_controlled_rgbd.launch.py'
MOUNT = 'src/panda_manipulation/urdf/panda_gz.urdf.xacro'
RADIUS_M = .002


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def capture_row(path, mount):
    snapshot = validate_snapshot(read(path / 'snapshot.json'))
    body = snapshot['body']
    result = read(path / 'result.json')
    world = path / 'world.sdf'
    world_hash = digest(world)
    if (result['final_state'] != 'SUCCESS' or result['strict_shutdown_verified'] is not True
            or result['manipulation_action_commanded'] is not False
            or result['snapshot_id'] != snapshot['snapshot_id']
            or result['source_commit'] != body['source_commit']
            or result['world_sha256'] != body['world_sha256'] or body['world_sha256'] != world_hash):
        raise ValueError(f'unbound or failed stationary capture: {path}')

    manifest = read(path / 'source_manifest.json')
    capture = read(path / 'experiment_config.json')
    files = manifest['files']
    combined = sha256()
    for name, value in sorted(files.items()):
        combined.update(name.encode() + b'\0' + value.encode() + b'\n')
    if (manifest['schema_version'] != 1 or manifest['source_commit'] != body['source_commit']
            or capture['source_commit'] != body['source_commit'] or capture['world_sha256'] != world_hash
            or capture['source_sha256'] != manifest['sha256'] or manifest['sha256'] != combined.hexdigest()):
        raise ValueError(f'archived capture and source inventory disagree: {path}')
    if files[MOUNT] != digest(mount):
        raise ValueError(f'archived mounting differs: {path}')
    camera, = ET.parse(world).findall("./world/model[@name='overhead_camera']")
    # Drop SDF formatting, not sensor parameters or frame names.
    for element in camera.iter():
        element.text = (element.text or '').strip() or None
        element.tail = None
    config = dict(camera_sha256=sha256(ET.tostring(camera)).hexdigest(),
                  estimator_sha256=files[ESTIMATOR], launch_sha256=files[LAUNCH],
                  mounting_sha256=files[MOUNT])
    scene = collision_world_scene(world, mount)
    target, = (b for b in scene['boxes'] if b['id'] == 'target_cube')
    xyz = target['pose_xyz']
    published = [body['selected_pose']['position'][k] for k in 'xyz']
    samples = body['samples']
    seeds = [s['detection']['rgb_seed_base'] for s in samples]
    if any(len(seed) != 3 or not all(isfinite(v) for v in seed) for seed in seeds):
        raise ValueError(f'non-finite or malformed RGB seed: {path}')
    xy = [median(seed[i] for seed in seeds) for i in range(2)]
    return dict(source_commit=body['source_commit'], snapshot_id=snapshot['snapshot_id'],
                source_manifest_sha256=digest(path / 'source_manifest.json'),
                result_sha256=digest(path / 'result.json'), world_sha256=world_hash,
                capture_config_sha256=digest(path / 'experiment_config.json'),
                nominal_center_m=xyz, rgb_seed_median_xy_m=xy, published_center_m=published,
                rgb_seed_xy_residual_m=[a-b for a,b in zip(xy,xyz[:2])],
                published_xyz_residual_m=[a-b for a,b in zip(published,xyz)],
                publication_count=len(samples),
                unique_rgb_inputs=len({s['detection']['input_lineage']['rgb_data_sha256'] for s in samples}),
                unique_depth_inputs=len({s['detection']['input_lineage']['points_data_sha256'] for s in samples}),
                rgb_acquisition_ns=[s['detection']['input_lineage']['rgb_stamp_ns'] for s in samples],
                depth_acquisition_ns=[s['detection']['input_lineage']['points_stamp_ns'] for s in samples]), config


def score(fit, holdout):
    if not fit or not holdout:
        raise ValueError('both fitting and held-out cohorts are required')
    centers = [tuple(row['nominal_center_m'][:2]) for row in fit + holdout]
    if len(centers) != len(set(centers)):
        raise ValueError('expected disjoint, distinct target positions')
    offset = [median(row['rgb_seed_xy_residual_m'][i] for row in fit) for i in range(2)]
    stages = {}
    for name, rows in (('fit',fit), ('held_out',holdout)):
        raw, corrected = [], []
        for row in rows:
            xy = row['rgb_seed_xy_residual_m']
            uncompensated = dist(xy, (0,0))
            compensated = dist(xy, offset)
            raw.append(uncompensated)
            corrected.append(compensated)
        evaluated = [dict(row, raw_xy_error_m=a, offline_offset_xy_error_m=b)
                     for row,a,b in zip(rows,raw,corrected)]
        stages[name] = dict(rows=evaluated, raw_within_2mm=sum(x <= RADIUS_M for x in raw),
                            offset_within_2mm=sum(x <= RADIUS_M for x in corrected),
                            raw_median_m=median(raw), offset_median_m=median(corrected),
                            raw_max_m=max(raw), offset_max_m=max(corrected))
    return dict(fit_median_xy_residual_m=offset, stages=stages)


def audit(fit, holdout, mount):
    configuration = None
    cohorts = []
    for root in (fit,holdout):
        rows = []
        for file in sorted(root.rglob('snapshot.json')):
            row, config = capture_row(file.parent,mount)
            if configuration is not None and configuration != config:
                raise ValueError(f'archived camera or estimator configuration differs: {file}')
            configuration = config
            rows.append(dict(row, capture=file.parent.relative_to(root).as_posix()))
        cohorts.append(rows)
    return dict(policy='archived_overhead_reference_diagnostic_v1', configuration=configuration,
                nominal_sdf_not_live_truth=True, threshold_xy_m=RADIUS_M,
                **score(*cohorts), used_for_control=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('fit','holdout','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    report = audit(args.fit,args.holdout,Path(MOUNT))
    with args.output.open('x', encoding='utf-8',newline='\n') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')

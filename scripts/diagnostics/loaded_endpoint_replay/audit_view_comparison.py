"""Replay retained camera frames and bind the two-view comparison to the run."""
import argparse
import json
from pathlib import Path

import cv2
from panda_manipulation.rgbd_target_pose_estimator import largest_red_region

from audit_vertical import digest, read
from compare_live_views import TOPICS, summarize


def inspect(base):
    result = read(base/'result.json')
    assert result['strict_shutdown'] and result['approach_executed'] and result['execution']['approach']['reached']
    assert not result['physical_grasp'] and not result['qualification']
    assert '[panda_hand_controller]: Received new action goal' not in (base/'launch.log').read_text()
    phases, files = [], {}
    for stage in ('pre_approach','endpoint'):
        value = read(base/f'{stage}_views.json')
        assert value['view_topics'] == TOPICS and value['rgb_only'] and not value['used_for_control']
        phases.append(value['samples'])
        for view, rows in value['samples'].items():
            stamps = [r['stamp_ns'] for r in rows]
            assert 0 <= len(stamps) <= 8
            assert all(x > value['floor_ros_ns'] for x in stamps) and stamps == sorted(set(stamps))
            assert all(r['area_px'] >= 0. for r in rows)
            if not rows:
                assert view not in value['first_images']
                continue
            witness = value['first_images'][view]
            image = base/witness['file']
            assert digest(image) == witness['sha256'] and witness['stamp_ns'] == stamps[0]
            region, _ = largest_red_region(cv2.imread(str(image)))
            assert rows[0]['area_px'] == (region.area_px if region else 0.)
            assert rows[0]['centroid_uv'] == ([region.centroid_u,region.centroid_v] if region else None)
            assert rows[0]['bounding_box'] == (list(region.bounding_box) if region else None)
            files[image.name] = witness['sha256']
        files[f'{stage}_views.json'] = digest(base/f'{stage}_views.json')
    summary = read(base/'view_comparison.json')
    assert summary['metrics'] == summarize(*phases) and summary['rgb_only']
    assert not any(summary[k] for k in ('pose_admitted','closure_authorized','qualification'))
    return dict(comparison=summary, source_receipts=files, result_sha256=digest(base/'result.json'),
                launch_log_sha256=digest(base/'launch.log'), physical_grasp=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    report = inspect(args.run)
    with args.output.open('x') as file:
        json.dump(report,file,indent=2,allow_nan=False)
        file.write('\n')
    print(report['comparison'])

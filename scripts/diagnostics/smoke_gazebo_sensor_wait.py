#!/usr/bin/env python3
"""Exercise the private wait observer ABI with both camera streams, not a pick trial."""

import argparse
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
import re
from shutil import which
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'scripts'), str(ROOT / 'src/panda_manipulation')]

from diagnostics.gazebo_sensor_wait_report import compare, read_waits
from diagnostics.gazebo_step_witness.report import load as read_steps
from diagnostics.gazebo_step_witness.smoke import SDK, SERVICE, attach, request
from diagnostics.run_render_adapter_probe import RENDER_VARS, TOPICS, camera_rates, digest, renderer, renderer_workers, stop_children
from panda_manipulation.resumable_experiment import atomic, read
from panda_manipulation.sensor_runtime import SENSOR_LIBRARY_PATTERN, bind_wait_world, runtime_file_errors

WITNESS = 'libpanda_sensor_wait_witness.so'
DEFERRAL_LIMIT_NS = 20_000_000
DEFERRAL_MARKER = 'PANDA_PERIODIC_RENDER_DEFER'


def deferral_stats(transcript, *, expected):
    lines = [line for line in transcript.splitlines() if DEFERRAL_MARKER in line]
    if not expected:
        if lines:
            raise ValueError('unregistered periodic render deferral in baseline')
        return None
    match = (re.fullmatch(r'(?:\[gzserver-\d+\] )?' + DEFERRAL_MARKER +
                          r' deferred=(\d+) expired=(\d+) max_deferred_age_ns=(\d+)', lines[0])
             if len(lines) == 1 else None)
    if not match:
        raise ValueError('missing or ambiguous finalized periodic render deferral evidence')
    deferred, expired, maximum_ns = map(int, match.groups())
    if expired > deferred or maximum_ns >= DEFERRAL_LIMIT_NS or (not deferred and maximum_ns):
        raise ValueError('periodic render deferral counters exceed the experiment contract')
    return dict(deferred_steps=deferred, blocking_fallbacks=expired, max_deferred_age_ns=maximum_ns)


def mapped_sensor(pid, expected):
    paths = set()
    for line in Path(f'/proc/{pid}/maps').read_text().splitlines():
        parts = line.split(None, 5)
        if len(parts) != 6:
            continue
        name = parts[-1]
        path = Path(name.removesuffix(' (deleted)'))
        if path.name == WITNESS or SENSOR_LIBRARY_PATTERN.fullmatch(path.name):
            if name.endswith(' (deleted)'):
                raise ValueError('deleted sensor mapping')
            paths.add(path.resolve(strict=True))
    if paths != {expected}:
        raise ValueError('wrong sensor mapping: ' + ', '.join(sorted(map(str, paths))))


def smoke(out, world, plugin, sensor, *, periodic_deferral=False):
    children = []
    native = out / 'native.csv'
    waits = out / 'wait.csv'
    with TemporaryDirectory(prefix='panda-sensor-wait-', dir='/tmp') as home, ExitStack() as files:
        env = {k: v for k, v in os.environ.items() if k not in RENDER_VARS}
        env.update(LP_NUM_THREADS='8', HOME=home, GZ_PARTITION='panda_sensor_wait_' + uuid.uuid4().hex,
                   ROS_DOMAIN_ID=str(100 + uuid.uuid4().int % 100), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')

        def spawn(argv, name):
            log = files.enter_context((out / name).open('x'))
            process = subprocess.Popen(argv, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            children.append(process)
            return process

        try:
            sdk = spawn([str(SDK), '--ros-args', '-p', 'world_sdf_file:=' + str(world)], 'sdk.log')
            for topic, log in zip(TOPICS, ('rgb.log', 'depth.log'), strict=True):
                spawn(['gz', 'topic', '-f', '-t', topic], log)

            def live():
                if any(p.poll() is not None for p in children):
                    raise ValueError('owned SDK or camera receiver exited before completion')

            ogre = Path(home) / '.gz/rendering/ogre2.log'
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                live()
                services = subprocess.run(['gz', 'service', '-l'], env=env, capture_output=True, text=True, timeout=4)
                if (services.returncode == 0 and SERVICE in services.stdout.splitlines()
                        and waits.is_file() and ogre.is_file() and 'GL_RENDERER' in ogre.read_text(errors='replace')):
                    break
                time.sleep(.05)
            else:
                raise ValueError('owned SDK did not arm the wait recorder and renderer')
            mapped_sensor(sdk.pid, sensor)
            actual_renderer = renderer(ogre.read_text(errors='replace'))
            workers = renderer_workers(sdk.pid)
            if 'llvmpipe' not in actual_renderer or workers != {f'llvmpipe-{i}': 1 for i in range(8)}:
                raise ValueError('could not bind the same eight-worker software renderer')
            attach(plugin, native, env)
            deadline = time.monotonic() + 7
            while time.monotonic() < deadline:
                live()
                time.sleep(.1)
            mapped_sensor(sdk.pid, sensor)
            if not all(p.is_file() and p.stat().st_size == 0 for p in (native, waits)):
                raise ValueError('an observer is missing or wrote during physics')
            request('/server_control', 'ServerControl', 'stop: true', env)
            if sdk.wait(timeout=15) != 0:
                raise ValueError('owned SDK did not exit cleanly')
        finally:
            stop_children(reversed(children))

    transcript = (out / 'sdk.log').read_text(errors='replace')
    deferral = deferral_stats(transcript, expected=periodic_deferral)
    if any(transcript.count(marker) != 1 for marker in ('PANDA_SENSOR_WAIT_WITNESS finalized=1', 'PANDA_STEP_WITNESS finalized=1')):
        raise ValueError('both observers must prove exactly one clean closure')
    lanes, trace = read_steps(native, sdk.pid, monotonic_diagnostic=True)
    observed_waits = read_waits(waits, sdk.pid)
    crosscheck = compare(lanes, observed_waits, earliest_ns=0, exposure_ns=1_000_000_000)
    rates = {name: camera_rates((out / name).read_text()) for name in ('rgb.log', 'depth.log')}
    if not all(rates.values()):
        raise ValueError('RGB and depth rate observations are required')
    result = dict(sdk_pid=sdk.pid, mapped_sensor=str(sensor), renderer=actual_renderer, workers=workers,
                camera_rates=rates, native_trace=trace, wait_steps=len(observed_waits),
                aligned_steps=crosscheck['matched_intervals'], render_wait_steps=crosscheck['render_wait_steps'],
                native_sha256=digest(native), wait_sha256=digest(waits),
                no_trace_write_during_physics=True, clean_exit=True, controller_commands=0,
                verdict='observer_abi_and_alignment_verified', formal_slots=0)
    if periodic_deferral:
        result.update(periodic_deferral=deferral, verdict='periodic_deferral_abi_and_alignment_verified')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for key in ('reference', 'plugin', 'sensor', 'output-dir'):
        p.add_argument('--' + key, type=Path, required=True)
    p.add_argument('--expect-periodic-deferral', action='store_true')
    a = p.parse_args()
    root = ROOT / 'artifacts/runs'
    ref, plugin, sensor = (path.resolve(strict=True) for path in (a.reference, a.plugin, a.sensor))
    out = a.output_dir.resolve()
    if (out == root or out.exists() or not all(path.is_relative_to(root) for path in (ref, out, plugin, sensor))
            or plugin.name != 'libpanda_step_witness.so' or sensor.name != WITNESS):
        raise ValueError('require private source, observer libraries and a new private output directory')
    if not which('gz'):
        raise ValueError('gz CLI missing; source the Gazebo/Jazzy vendor environment before the smoke')
    prior = read(ref / 'plan.json')
    runtime = prior['runtime']['selected_sensor_runtime']
    if (prior['policy'] != 'paired_pad_full_load_sdk_affinity_v1' or prior['plugin_sha256'] != digest(plugin)
            or runtime_file_errors(runtime)):
        raise ValueError('require the sealed prior SDK and step observer')
    snapshot = read(ref / 'source/snapshot.json')
    original = ref / 'baseline/python/world.sdf'
    if digest(original) != snapshot['body']['world_sha256']:
        raise ValueError('original world differs from controlled acquisition')
    out.mkdir(parents=True, exist_ok=False)
    world = out / 'world.sdf'
    world.write_bytes(bind_wait_world(original.read_bytes(), runtime['selected_sensor']['library_path'], sensor, out / 'wait.csv'))
    policy = 'periodic_render_deferral_smoke_v1' if a.expect_periodic_deferral else 'sensor_wait_observer_smoke_v1'
    plan = dict(policy=policy, scope='ABI and timing alignment only; no robot',
                sdk=runtime, source_world_sha256=digest(original), diagnostic_world_sha256=digest(world),
                sensor_sha256=digest(sensor), step_plugin_sha256=digest(plugin), formal_slots=0)
    atomic(out / 'plan.json', plan)
    with (root / 'normal_release_family.lock').open('a+') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = smoke(out, world, plugin, sensor, periodic_deferral=a.expect_periodic_deferral)
    if (runtime_file_errors(runtime) or plan['diagnostic_world_sha256'] != digest(world)
            or plan['sensor_sha256'] != digest(sensor) or plan['step_plugin_sha256'] != digest(plugin)):
        raise ValueError('fixture input or observer changed during capture')
    atomic(out / 'result.json', result)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, subprocess.TimeoutExpired) as error:
        print('REFUSED:', error, file=sys.stderr)
        raise SystemExit(2)

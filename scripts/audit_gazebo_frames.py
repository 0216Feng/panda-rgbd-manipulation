#!/usr/bin/env python3
"""Offline Gazebo parent-frame projection; no robot or scene commands."""
import argparse
from hashlib import sha256
import importlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/panda_manipulation'))
from panda_manipulation.physical_frame_readback import project
from panda_manipulation.resumable_experiment import atomic

MAXIMUM_INPUT_BYTES = 32*1024*1024
MAXIMUM_FRAMES = 4096


def message_types():
    # Jazzy vendors generated protobuf modules outside normal site-packages.
    from ament_index_python.packages import get_package_prefix
    prefix = Path(get_package_prefix('gz_msgs_vendor'))
    for path in (prefix/'lib/python', prefix/'opt/gz_msgs_vendor/lib/python'):
        if (path/'gz/msgs10').is_dir():
            sys.path.insert(0, str(path))
            break
    import gz.msgs10
    sys.modules['gz.msgs'] = gz.msgs10
    return (importlib.import_module('gz.msgs10.scene_pb2').Scene,
            importlib.import_module('gz.msgs10.pose_v_pb2').Pose_V)


def decode_messages(raw, message_type):
    from google.protobuf import json_format
    decoder, offset, messages = json.JSONDecoder(), 0, []
    while offset < len(raw):
        if raw[offset].isspace():
            offset += 1
            continue
        value, offset = decoder.raw_decode(raw, offset)
        message = message_type()
        json_format.ParseDict(value, message)
        messages.append(message)
        if len(messages) > MAXIMUM_FRAMES:
            raise ValueError('pose-frame limit exceeded; no truncated pass')
    return messages


def input_bytes(path):
    with path.open('rb') as stream:
        raw = stream.read(MAXIMUM_INPUT_BYTES+1)
    if len(raw) > MAXIMUM_INPUT_BYTES:
        raise ValueError('an input exceeds the 32 MiB bound')
    return raw


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, required=True, help='original gz.msgs.Scene text response')
    parser.add_argument('--poses', type=Path, required=True, help='original concatenated Pose_V JSON messages')
    parser.add_argument('--urdf', type=Path, required=True, help='actual spawned robot description')
    parser.add_argument('--output', type=Path, required=True, help='new, non-existing JSON report')
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error('output exists; choose a new report without replacing old evidence')
    try:
        inputs = {name: input_bytes(getattr(args, name)) for name in ('scene', 'poses', 'urdf')}
    except (ValueError, OSError) as error:
        parser.error(str(error))
    Scene, PoseV = message_types()
    from google.protobuf import text_format
    scene = Scene()
    text_format.Parse(inputs['scene'].decode(), scene)
    result = project(scene, decode_messages(inputs['poses'].decode(), PoseV), ET.fromstring(inputs['urdf']))
    result['inputs_sha256'] = {name: sha256(raw).hexdigest() for name, raw in inputs.items()}
    atomic(args.output, result)
    print(f'Projected {len(result["frames"])} physical pose frames; no grasp/qualification verdict awarded.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

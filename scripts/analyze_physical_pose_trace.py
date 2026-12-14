#!/usr/bin/env python3
"""Locate physical tilt observations relative to existing task logs, read-only."""
import argparse
import json
from pathlib import Path
from panda_manipulation.physical_pose_trace import tilt_timeline


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace',type=Path,required=True)
    parser.add_argument('--log',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--maximum-tilt-deg',type=float,default=15.)
    args=parser.parse_args()
    report=tilt_timeline(json.loads(args.trace.read_text()),args.log.read_text(),args.maximum_tilt_deg)
    with args.output.open('x',encoding='utf-8') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print(json.dumps(report,allow_nan=False))


if __name__=='__main__':
    main()

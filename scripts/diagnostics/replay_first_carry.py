"""Replay a retained first transfer without changing the original task decision."""
import argparse
import json
from hashlib import sha256
from pathlib import Path

from panda_manipulation.first_carry_witness import replay
from panda_manipulation.resumable_experiment import atomic, read


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path,help='run directory with carry-native.jsonl and python/result.json')
    parser.add_argument('output',type=Path)
    parser.add_argument('--quarantine-same-stamp',action='store_true',help='omit ambiguous joint/controller joins for diagnosis only')
    a=parser.parse_args()
    stored=a.capture/'python/result.json'
    task=read(stored)
    summary,_=replay(a.capture/'carry-native.jsonl',task['pipeline_result'],a.capture/'python/world.sdf',
                     quarantine_same_stamp=a.quarantine_same_stamp)
    summary.update(original_result=task['final_state'],result_sha256=sha256(stored.read_bytes()).hexdigest(),commands_sent=0)
    atomic(a.output,summary)
    print(json.dumps(summary,allow_nan=False))


if __name__=='__main__':
    main()

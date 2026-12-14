#!/usr/bin/env python3
"""Verify published derived evidence; optional Git checks require local history."""
import argparse
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.public_recovered_evidence import verify_directory


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,default=ROOT/'artifacts/baselines/recovered_cohort_20261028')
    parser.add_argument('--with-git',action='store_true')
    args=parser.parse_args(argv)
    print(json.dumps(verify_directory(args.directory,repo=ROOT if args.with_git else None),sort_keys=True));return 0


if __name__=='__main__':
    try:raise SystemExit(main())
    except (OSError,ValueError,KeyError,TypeError) as error:
        print('REFUSED: '+str(error),file=sys.stderr);raise SystemExit(1)

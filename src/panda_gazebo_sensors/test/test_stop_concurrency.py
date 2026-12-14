"""Bound native processes and preserve the old failure, not a physical SDK test."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time


def run(executable, mode, repetition):
    started = time.monotonic()
    try:
        result = subprocess.run([str(executable), mode], capture_output=True, text=True, timeout=5)
        row = dict(timed_out=False, return_code=result.returncode, stdout=result.stdout, stderr=result.stderr)
    except subprocess.TimeoutExpired as error:
        def decoded(value):
            return value.decode(errors='replace') if isinstance(value, bytes) else value or ''
        row = dict(timed_out=True, return_code=None, stdout=decoded(error.stdout), stderr=decoded(error.stderr))
    return dict(row, mode=mode, repetition=repetition, elapsed_s=time.monotonic() - started,
                executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--original', type=Path, required=True)
    parser.add_argument('--serialized', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    args = parser.parse_args()
    rows = []
    for implementation, executable in (('original', args.original), ('serialized', args.serialized)):
        for repetition in range(1, 4):
            row = dict(run(executable, 'overlap', repetition), implementation=implementation)
            rows.append(row)
            args.report.write_text(json.dumps(rows, indent=2, allow_nan=False) + '\n')
            print(json.dumps(row), flush=True)
    for mode in ('empty', 'sequential'):
        row = dict(run(args.serialized, mode, 1), implementation='serialized')
        rows.append(row)
        args.report.write_text(json.dumps(rows, indent=2, allow_nan=False) + '\n')
        print(json.dumps(row), flush=True)
    for row in rows:
        if row['implementation'] == 'original':
            assert row['timed_out'] and row['return_code'] is None, row
            assert all(marker in row['stdout'] for marker in ('FIRST_STOP_BEGIN', 'SECOND_STOP_BEGIN', 'WORKER_EXIT')), row
            assert row['stdout'].count('_STOP_END') == 1, row
        else:
            assert not row['timed_out'] and row['return_code'] == 0 and not row['stderr'], row
            marker = 'EMPTY_REPEATED_STOP_END' if row['mode'] == 'empty' else 'REPEATED_STOP_END'
            assert marker in row['stdout'], row
    print('Pinned native Stop race reproduced; serialization passes, full SDK world qualification still pending.')


if __name__ == '__main__':
    main()

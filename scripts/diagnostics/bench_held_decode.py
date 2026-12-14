"""Compare lossless wire representations of an archived held window, without ROS motion."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic_ns, thread_time_ns

from panda_manipulation.held_state_window import COMPACT_SCHEMA, decode_receipts
from panda_manipulation.resumable_experiment import atomic


def encode_compact(raw):
    result=deepcopy(raw)
    result['schema']=COMPACT_SCHEMA
    table={}

    def symbol(text):
        return table.setdefault(text,len(table))

    for row in result['contacts']:
        row['publisher']=symbol(row['publisher'])
        row['pairs']=[[symbol(name) for name in pair] for pair in row['pairs']]
    for row in result['poses']:
        for field in ('publisher','frame','child'):
            row[field]=symbol(row[field])
    result['symbols']=list(table)
    return result


def distribution(numbers):
    ordered=sorted(numbers)
    return dict(median=ordered[len(ordered)//2],p95=ordered[int(.95*(len(ordered)-1))],maximum=ordered[-1])


def measure(raw, iterations):
    full=json.dumps(raw,separators=(',',':'),allow_nan=False)
    compact=json.dumps(encode_compact(raw),separators=(',',':'),allow_nan=False)
    wires=[full,compact];both=[[],[]]
    for i,message in enumerate(wires):
        if decode_receipts(message,compact=bool(i))!=raw:
            raise ValueError('encoded evidence is not equivalent')
    for n in range(iterations):
        for i in (n%2,1-n%2):
            before=monotonic_ns();cpu=thread_time_ns()
            decode_receipts(wires[i],compact=bool(i))
            used=thread_time_ns()-cpu;wall=monotonic_ns()-before
            both[i].append((wall,used,max(0,wall-used)))
    return {name:dict(bytes=len(message.encode()),wall_ns=distribution([p[0] for p in rows]),
                      thread_cpu_ns=distribution([p[1] for p in rows]),non_thread_cpu_ns=distribution([p[2] for p in rows]))
            for name,message,rows in zip(('full','compact'),wires,both,strict=True)}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--step',default='cartesian_pre_place_transfer_stage_1_of_4')
    p.add_argument('--iterations',type=int,default=500)
    a=p.parse_args()
    if not 50<=a.iterations<=5000:p.error('iterations must be between 50 and 5000')
    stored=a.capture.read_bytes();task=json.loads(stored)['pipeline_result']
    row,=[r['late_held_dispatch'] for r in task['arm_timing_events'] if r['step']==a.step]
    raw=row['raw']
    result=dict(capture_sha256=sha256(stored).hexdigest(),step=a.step,iterations=a.iterations,
                contacts=len(raw['contacts']),poses=len(raw['poses']),scope='archived snapshot; re-encoded; no live scheduling inference',
                timing=measure(raw,a.iterations),controller_commands=0,formal_slots=0)
    atomic(a.output,result);print(json.dumps(result))


if __name__=='__main__':
    main()

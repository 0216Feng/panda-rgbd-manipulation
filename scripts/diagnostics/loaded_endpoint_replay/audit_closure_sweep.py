"""Regrade model contact over the full symmetric closing range."""
import argparse
from math import isfinite
from pathlib import Path

from audit_overhead_reference import digest, read
from panda_manipulation.resumable_experiment import atomic


FINGERS = {'panda_leftfinger','panda_rightfinger'}
SCHEDULE = [i*.0005 for i in range(80,47,-1)]


def grade(log, expected_key='0'):
    rows = []
    first = {}
    seen = set()
    reasons = set()
    for line in log.splitlines():
        if not line.startswith('GRASP '):
            continue
        _,key,opening,pos,rot,unintended,*pairs = line.split()
        o,p,r = map(float,(opening,pos,rot))
        if (key!=expected_key or not all(isfinite(v) and 0<=v<=1e-5 for v in (p,r))
                or len(rows)>=len(SCHEDULE) or o!=SCHEDULE[len(rows)] or unintended not in ('0','1')):
            raise ValueError('invalid closure sample')
        contacts = set()
        for pair in pairs:
            a,b = pair.split('/')
            link = b if a=='target_cube' else a if b=='target_cube' else None
            if link not in FINGERS:
                reasons.add('unexpected_contact_pair')
            else:
                contacts.add(link)
                first.setdefault(link,o)
        if unintended=='1':
            reasons.add('unintended_collision')
        if not seen<=contacts:
            reasons.add('contact_disappeared')
        seen |= contacts
        rows.append(dict(opening_m=o,contact_links=sorted(contacts),unintended=unintended=='1'))
    if len(rows)!=len(SCHEDULE):
        raise ValueError('incomplete closure sweep')
    if rows[0]['contact_links']:
        reasons.add('contact_at_open_start')
    if set(rows[-1]['contact_links'])!=FINGERS:
        reasons.add('missing_terminal_bilateral_contact')
    gap = abs(first['panda_leftfinger']-first['panda_rightfinger']) if set(first)==FINGERS else None
    return dict(passed=not reasons, reasons=sorted(reasons), first_contact_m=first,
                first_contact_opening_difference_m=gap,samples=rows)


def audit(run,log,binary=None,parameters=None):
    prior = read(run/'result.json')
    if (not prior['contact_passed'] or prior['live_closure_permission']
            or prior['physical_grasp'] or digest(run/'0.cdr')!=prior['request_sha256']
            or digest(run/'scene-1.cdr')!=prior['scene_cdr_sha256']):
        raise ValueError('expected unchanged measured state and collision scene')
    return dict(policy='measured_closure_mesh_sweep_v1',
                source_result_sha256=digest(run/'result.json'), sweep_log_sha256=digest(log),
                **({'checker_sha256':digest(binary),'parameters_sha256':digest(parameters)}
                   if binary is not None and parameters is not None else {}),
                physical_grasp=False, live_closure_permission=False, qualification=False,
                **grade(log.read_text()))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('run','log','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--binary',type=Path)
    parser.add_argument('--parameters',type=Path)
    args = parser.parse_args()
    if (args.binary is None)!=(args.parameters is None):
        parser.error('--binary and --parameters must be provided together')
    report = audit(args.run,args.log,args.binary,args.parameters)
    atomic(args.output,report)
    print(report['passed'],report['first_contact_m'],report['reasons'])

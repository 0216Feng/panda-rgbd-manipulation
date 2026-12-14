"""Recompute fixed grasp edge verdicts and paired eligibility from the retained log."""
import argparse
from collections import Counter
import json
from pathlib import Path

from audit_grasp_motion import audit
from audit_vertical import digest, read
from check_grasp_edges import classify, schedule_rows


def inspect(run, contact, motion):
    plan, result = (read(run / name) for name in ('plan.json', 'result.json'))
    evidence = audit(contact, motion)
    assert plan['motion_result_sha256'] == evidence['result_sha256']
    assert not result['continuous_proof'] and not result['commands'] and not result['qualification']
    log, schedule = run / 'checker.log', run / 'schedule.txt'
    assert digest(log) == result['checker_log_sha256'] and digest(schedule) == plan['schedule_sha256']
    rows, expected = schedule_rows(motion, evidence, read(motion / 'result.json'))
    assert rows == schedule.read_text().splitlines()
    summary = classify(log.read_text(), expected)
    assert summary == result['summary'] and len(expected) == result['edges']
    assert sum(n for *_, n in expected.values()) == result['sampled_states']
    slots, admitted, counts = {}, {}, Counter()
    for key, row in summary.items():
        counts[row['mode']+'_paths'] += 1
        if row['admitted']:
            slots.setdefault(row['branch'], set()).add(row['mode'])
            admitted[key] = row
            counts[row['mode']+'_admitted'] += 1
    return dict(plan=plan, result=result, counts=counts, admitted=list(admitted),
        paired_slots=[k for k,v in slots.items() if v == {'control','shifted'}],
        shifted_only_slots=[k for k,v in slots.items() if v == {'shifted'}],
        result_sha256=digest(run / 'result.json'), physical_grasp=False, qualification=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('run','contact','motion','output'):
        parser.add_argument('--'+name, type=Path, required=True)
    args = parser.parse_args()
    report = inspect(args.run,args.contact,args.motion)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')
    print(report['counts'],report['paired_slots'],report['shifted_only_slots'])

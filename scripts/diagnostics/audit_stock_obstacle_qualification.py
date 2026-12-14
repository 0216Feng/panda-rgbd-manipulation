"""Regrade every recorded centered obstacle qualification slot, retaining failures and unrun slots."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import run_stock_obstacle_qualification as cli


def replay_missing_supervision(store,group,key,attempt,code,verdict):
    """A producer terminal does not establish the collector's OS exit or process cleanup."""
    receipt=store.root/'supervision'/f'{group}-{key}-{attempt:03d}.json'
    if receipt.is_file():
        report=json.loads(receipt.read_text())
        if report['return_code']!=code:raise ValueError('supervisor and journal exit codes differ: '+key)
        return verdict
    if code is not None or len(store.events)<2:
        raise ValueError('missing supervisor receipt outside recorded crash recovery: '+key)
    recorded,halt=(e['body'] for e in store.events[-2:])
    value=recorded['value']
    if (recorded['kind']!='RECORDED' or halt['kind']!='HALTED' or
            halt['value'].get('reason')!='terminal evidence at crash recovery failed; no replacement' or
            (value.get('group'),value.get('slot'),value.get('attempt'))!=(group,key,attempt) or
            value['return_code'] is not None):raise ValueError('missing supervision is not bound to this recovery halt: '+key)
    return dict(verdict,passed=False,integrity_verified=False,errors=verdict['errors']+
                ['collector exit/cleanup not durably proven before dispatcher crash'])


def audit(root):
    from run_connected_obstacle_qualification import Session as Connected
    from run_pitched_obstacle_qualification import Session as Pitched
    from run_settled_obstacle_qualification import Session as Settled
    from run_scene_handoff_qualification import Session as Synced
    from run_bounded_transfer_obstacle import Session as Bounded
    from run_scene_origin_obstacle import Session as Origin
    from run_postplan_hold_obstacle import Session as Held
    from run_bounded_hand_obstacle import Session as BoundedHand,QuinticSession,EightWorkerSession,EightWorkerNominalSession
    policy=json.loads((root/'plan.json').read_text())['body']['policy']
    store={s.policy:s for s in (cli.Session,Connected,Pitched,Settled,Synced,Bounded,Origin,Held,
                                BoundedHand,QuinticSession,EightWorkerSession,EightWorkerNominalSession)}[policy](root)
    adapter=cli.Adapter(store)
    if store.state not in ('HALTED','COMPLETED'):raise ValueError('only closed qualification sessions can be archived')
    store.verify_evidence()
    if store.corpus is not None:cli.goal.base.runner.verify_inputs(store)
    rows={}
    for group in ('sources','tasks'):
        rows[group]=[]
        for r in store.rows[group]:
            key=r['scene_id'] if group=='sources' else r['case_id']
            row=dict(slot=key,status=r['status'],attempts=len(r['attempts']))
            if r['status']=='RECORDED':
                attempt=r['attempts'][-1];directory=store.root/attempt['directory']
                verdict=adapter.grade(store,group,r,directory,r['collector_return_code'])
                verdict=replay_missing_supervision(store,group,key,attempt['attempt'],r['collector_return_code'],verdict)
                if cli.protocol.canonical(verdict)!=cli.protocol.canonical(r['verdict']):
                    raise ValueError('saved verdict differs from independent replay: '+key)
                row.update(passed=verdict['passed'],integrity_verified=verdict['integrity_verified'],
                    errors=verdict['errors'],return_code=r['collector_return_code'])
                if group=='sources':
                    binding=verdict['input_binding']
                    if binding:row.update(snapshot_id=binding['snapshot_id'],world_sha256=binding['world_sha256'])
                else:
                    row.update(physics=verdict['metrics'],state=verdict['task_state'],controller_failure=verdict['controller_failure'])
                    result=json.loads((directory/'result.json').read_text())
                    t=result.get('native_result' if r['backend']=='native' else 'pipeline_result') or {}
                    row.update(reason=t.get('reason',t.get('failure_reason')),computation_s=(t.get('computation_budget') or {}).get('consumed_s'),
                        wall_s=verdict['elapsed_s'],result_sha256=sha256((directory/'result.json').read_bytes()).hexdigest())
            rows[group].append(row)
    s=store.summary()
    nominal=s.get('nominal_qualification_passed')
    result=dict(policy=store.policy,source_commit=store.plan['body']['source_commit'],state=s['state'],
        plan_id=store.plan['plan_id'],head_event_id=s['head_event_id'],corpus_id=s['corpus_id'],
        halt_reason=s['halt_reason'],backends=s['backends'],source_passes=s['source_successes'],
        six_of_six=s.get('centered_qualification_passed',nominal is True and s['recorded_tasks']==6),
        stable_acceptance_completed=False,**rows)
    if nominal is not None:result['nominal_qualification_passed']=nominal
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();data=audit(a.root)
    with a.output.open('x') as f:json.dump(data,f,indent=2,allow_nan=False);f.write('\n')
    print(data['state'],data['six_of_six'])

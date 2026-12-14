"""Regrade the frozen release-first center pair: distinguish nominal, measured and dispatched."""
import argparse
from math import degrees
from pathlib import Path
from run_center_pad_pair import ROOT,read,sha,grade,atomic
from panda_manipulation.neutral_pre_place import verified,FIELD
from panda_manipulation.release_first_pre_place import POLICY


def require(condition,why):
    if not condition:raise ValueError(why)


def audit(root):
    spec=read(root/'pair.json');summary=read(root/'summary.json')
    commit=spec['runtime']['source_commit']
    require(spec['release_first'] and spec['clearance_search'] and not summary['qualification'] and
            summary['formal_slots_added']==0 and [r['case'] for r in summary['cases']]==['stock','effort'],
            'not a frozen release-first pair')
    result=dict(source_commit=commit,formal_slots_added=0,qualification=False,cases={})
    for row in summary['cases']:
        case=row['case'];base=root/case;file=base/'ranked/result.json'
        require(grade(root,case,commit)==row==read(base/'grade.json') and sha(file)==row['result_sha256'],
                'frozen grade or capture changed')
        t=read(file)['pipeline_result'];events=t['private_prediction_events']
        chosen,=[r for r in t['grasp_candidate_prevalidation_results']
                 if r['feasible'] and r['candidate_id']==t['selected_grasp_candidate_id']]
        checks=chosen['loaded_path_checks'];stages=[r['stage'] for r in checks]
        require(stages==['lift','transfer',*(f'descent_{i}' for i in range(1,7)),'release_state','retreat','home']
                and all(r['success'] and r['executed'] is False for r in checks)
                and verified(checks[1],events) and checks[1][FIELD]['seed_policy']==POLICY,
                'missing selected full nominal suffix or release provenance')
        measured=t['calibrated_suffix_audit']
        require(measured['pre_transfer_attachment_check']['passed'] and row['state']=='FAILED' and row['strict_shutdown'],
                'expected measured held owner and retained physical failure')
        obs=dict(physical=row['state'],capture_sha256=sha(file),nominal_stages=stages,
                 selected_candidate=t['selected_grasp_candidate_id'],nominal_release_sequence=checks[1][FIELD]['release_first']['place_sequence'],
                 measured_preview_passed=measured['preview_passed'],failure_reason=row['failure_reason'])
        carries=[e for e in t['arm_action_deadline_events'] if 'loaded_transfer_watch' in e]
        if case=='stock':
            e,=carries;w=e['loaded_transfer_watch'];last=w['samples'][-1]
            require(measured['preview_passed'] and e['outcome']=='FAILED' and e['cancellation']['verified'] and
                    not e['stop_unconfirmed'] and w['trigger']['reason']=='drift' and not last['passed'] and
                    degrees(w['contract']['maximum_rotation_rad'])==1. and w['contract']['maximum_translation_m']==.002
                    and last['rotation_rad']>w['contract']['maximum_rotation_rad'] and last['translation_m']<.002
                    and w['contract']['physical_stop_verified'] is False,
                    'missing confirmed drift stop')
            obs.update(carry_dispatched=True,cancel_verified=True,watch_samples=len(w['samples']),
                       trigger_rotation_deg=degrees(last['rotation_rad']),trigger_translation_mm=last['translation_m']*1000,
                       trigger_after_watch_sim_s=(last['ros_ns']-w['acquisition_start_ros_ns'])*1e-9)
        else:
            require(not carries and not measured['preview_passed'] and row['failure_reason']==
                    'calibrated suffix preview start: loaded branch needs fresh stationary measured feedback',
                    'expected a pre-dispatch freshness refusal')
            obs.update(carry_dispatched=False)
        result['cases'][case]=obs
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    a=p.parse_args();root=a.root.resolve();out=a.output.resolve()
    require(root.is_relative_to(ROOT/'artifacts/runs') and out.is_relative_to(root) and not out.exists(),'fresh local output required')
    value=audit(root);atomic(out,value);print(value)

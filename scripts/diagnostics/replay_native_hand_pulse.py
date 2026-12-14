"""Regrade the retained native-source pulse, including its failed task and interval coverage."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/panda_manipulation'))
from panda_manipulation.native_pulse_stream import replay,require
from panda_manipulation.pulse_settling_window import bounded,score
from panda_manipulation.resumable_experiment import atomic,read
from panda_manipulation.settling_disturbance import HAND_PROFILE,report


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def audit(d):
    p=read(d/'plan.json');diag=read(d/'diagnostic.json');root=d/'python'
    original=read(root/'result.json');t=original['pipeline_result']
    fresh='--fresh-handoff-entry' in p['python']
    expected='SUCCESS' if fresh else 'FAILED'
    require(original['final_state']==t['final_state']==original['physical_row']['final_state']==diag['physical_capture']==expected,
            'registered comparison outcome changed')
    require(original['strict_shutdown_verified'] and diag['formal_slots']==0,'wrong scope or shutdown')
    for group,code in [('source',0),('python',0 if fresh else 1)]:
        receipt=read(d/(group+'-supervisor.json'))
        require(receipt['return_code']==code and receipt['producer_result_present'] and not receipt['cancelled']
                and receipt['cleanup']==dict(actions=[],remaining=[],forced=False,visibility_error=None),'bad supervision')
        require(read(d/group/'experiment_config.json')['source_commit']==p['source_commit']==diag['source_commit'],'wrong source')
    require(read(d/'source/result.json')['snapshot_id']==read(root/'experiment_config.json')['controlled_target_snapshot']['snapshot_id']
            ==diag['snapshot_id'],'different visual input')
    py,=root.glob('trial_001_telemetry_*/pulse_streams.json')
    cdr=d/'native-stream.jsonl'
    require([digest(root/'result.json'),digest(py),digest(cdr)]==
            [diag[k] for k in ('result_sha256','streams_sha256','native_stream_sha256')],'changed receipt bytes')
    pulse=report((root/'trial_001.log').read_text().splitlines(),t,HAND_PROFILE)
    require(pulse==original['settling_disturbance'] and pulse['injection_verified'] and pulse['reset_then_admitted'],
            'original pulse or settling window not verified')
    raw,window=replay(cdr,t,pulse)
    require(window==diag['native_window'] and score(read(py),t,pulse)==diag['outcome'],'stream regrade differs')
    gaps={}
    for k in ('joints','contacts'):
        rows=bounded(raw[k],window['clear_ns'],window['end_ns'])
        obs=list(zip(rows,rows[1:]))
        gaps[k]=dict(frames_with_boundaries=len(rows),publisher_count=len({r['gid'] for r in rows}),
                     max_publication_sequence_step=max(b['seq']-a['seq'] for a,b in obs),
                     max_receiver_gap_ms=max(b['wall']-a['wall'] for a,b in obs)/1e6,
                     max_stamp_gap_ms=max(b['stamp']-a['stamp'] for a,b in obs)/1e6)
    if fresh:
        require(t['fresh_handoff_entry'] and diag['entry_waits']==0 and not any('fresh_entry' in e for e in t['outside_handoffs'])
                and original['physical_row']['home_feedback']['final_state']=='SUCCESS','different fresh-entry compatibility case')
        require(window['observation']=='stream_verified' and diag['outcome']['observation']=='insufficient'
                and window['post_stable_pose_publications']==0,'cross-observer evidence changed')
        return dict(source=p['source_commit'],snapshot_id=diag['snapshot_id'],native_sha256=digest(cdr),
                    observer_sha256=p['observer_sha256'],result_sha256=digest(root/'result.json'),formal_slots=0,
                    physical_state=expected,home_verified=True,strict_shutdown=True,stream_gaps=gaps,
                    python_window=diag['outcome']['observation'],native_window=window['observation'],
                    low_speed_ms=window['stable_after_ms'],new_pose_after_low_speed=window['post_stable_pose_publications'],
                    pulse_verified=True,entry_waits=0,whole_diagnostic_passed=False,
                    note='No stale-entry branch exercised; good native evidence does not override incomplete Python coverage.')
    h=t['outside_handoffs'][-1];actions=[a for a in t['arm_action_deadline_events'] if a['transport_attempted']]
    require(h['status']=='REFUSED' and not h['scene_reads'] and not h['commands'] and
            all(a['stage']!=h['step'] for a in actions) and t['failure_reason']=='outside stationary handoff: '+h['reason'],
            'different task refusal')
    return dict(source=p['source_commit'],formal_slots=0,snapshot_id=diag['snapshot_id'],native_sha256=digest(cdr),
                observer_sha256=p['observer_sha256'],result_sha256=digest(root/'result.json'),stream_gaps=gaps,
                pulse_verified=True,window_observation=window['observation'],window_reason=window['reason'],
                peak_finger_m_s=window['peak_finger_m_s'],measured_motion=window['measured_finger_excursion'],
                physical_state='FAILED',strict_shutdown=True,failed_stage=h['step'],failure_reason=h['reason'],
                elapsed_before_refusal_ms=h['elapsed_s']*1000,last_command=actions[-1]['stage'],scene_reads=0,
                note='Four single-writer channels were verified; identity does not remove a wall-time coverage gap.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path);a=parser.parse_args();verified=audit(a.run)
    if a.output:atomic(a.output,verified)
    print(json.dumps(verified,allow_nan=False))

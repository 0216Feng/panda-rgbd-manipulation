"""Audit measured monitor/cache pairs and the post-probe refusal; do not promote development trials."""
from hashlib import sha256
import argparse
import json
from pathlib import Path
import re
import numpy as np
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.settled_obstacle_qualification import origin_registry


def read(p):return json.loads(p.read_text())
def digest(p):return sha256(p.read_bytes()).hexdigest()
def require(ok,why):
    if not ok:raise ValueError(why)


def observed(folder):
    path=folder/'result.json';r=read(path);t=r['pipeline_result'];cfg=read(folder/'experiment_config.json')
    require(r['final_state']=='SUCCESS' and not origin_registry.capture_errors('python',cfg,t,directory=folder),'origin capture differs')
    rows=[]
    for event in t['outside_handoffs']:
        for item in event['scene_reads']:
            if item['status']!='MATCHED':continue
            source=item['origin'];cache=np.array(source['cache_before']);after=np.asarray(item['observed']['positions'])
            fb=item['after']['positions'];before=item['before']['positions']
            rows.append(dict(step=event['step'],server_counts=[source['origin_servers'],source['standard_servers']],
                monitor_before_ns=source['monitor_before_ns'],watermark_ns=source['requested_stamp_ns'],
                monitor_after_ns=source['monitor_after_ns'],monitor_topic=source['monitored_topic'],
                pre_cache_feedback_max_rad=max(abs(cache[:7]-before[:7])),
                pre_cache_monitor_max_rad=max(abs(cache[:7]-source['monitor_before'][:7])),
                post_cache_feedback_max_rad=max(abs(after[:7]-fb[:7])),elapsed_s=event['elapsed_s']))
    require(len(rows)==10 and all(v['server_counts']==[1,1] for v in rows),'incomplete scene handoff coverage')
    return dict(task_sha256=digest(path),graph=t['scene_authority_graph'],reads=rows,
                lift_m=r['physical_row']['lift_delta_m'],place_error_m=r['physical_row']['place_error_m'],
                final_tilt_deg=r['physical_row']['final_tilt_deg'],home=r['physical_row']['home_feedback']['final_state'])


def audit(runs):
    batch=runs/'origin_qualification_412179ea';q=read(batch/'independent_replay.json')
    require(q['state']=='HALTED' and q['source_passes']==3 and not q['six_of_six'] and len(q['tasks'])==6 and
            sum(v.get('passed') is True for v in q['tasks'])==4 and q['tasks'][-1]['status']=='UNRUN','qualification differs')
    slots=[v for v in q['tasks'] if v.get('passed') and v['slot'].endswith('.python')]
    tasks={}
    for v in slots:
        row=observed(batch/'tasks'/v['slot']/'attempt_001');require(row['task_sha256']==v['result_sha256'],'task hash differs')
        tasks[v['slot']]=row
    fail,=[v for v in q['tasks'] if v.get('passed') is False];folder=batch/'tasks'/fail['slot']/'attempt_001'
    r=read(folder/'result.json');t=r['native_result'];obs=t['native_payload_probe_observations'];probe,=obs
    require(digest(folder/'result.json')==fail['result_sha256'] and fail['slot'].endswith('negative_y_barrier.01.native') and
            t['executed_stage_names'][-1]=='cartesian_grasp_probe' and probe['success'] and probe['delta_m']>=.015 and
            t['payload_settling_events'][-1]['accepted'] and t['native_suffix_metrics']['completed'] and not t['native_payload_calibration_applied'],
            'post-probe refusal differs')
    m=re.fullmatch(r'joint state is nonfinite or moving: (panda_finger_joint[12]), position=([^,]+), velocity=([^,]+), speed_limit=([^,]+), position_finite=true, velocity_finite=true',t['reason'])
    require(m and abs(float(m[3]))>float(m[4])==.002,'finger refusal differs')
    finger=int(m[1][-1])+6;prior=t['native_payload_calibration']['feedback']['positions'][finger]
    initial=runs/'producer_negative_60839d7a/python/result.json';old=read(initial)
    require(old['final_state']=='FAILED' and 'ambiguous scene authority' in old['pipeline_result']['failure_reason']
            and not old['pipeline_result']['arm_action_deadline_events'] and not old['pipeline_result']['gripper_command_history'],
            'initial graph refusal differs')
    return dict(qualification_commit=q['source_commit'],plan_id=q['plan_id'],qualified=False,
        graph_development_refusal=dict(result_sha256=digest(initial),reason=old['pipeline_result']['failure_reason'],commands=0),
        negative_python_development=observed(runs/'producer_count_negative_412179ea/python'),
        qualification_python=tasks,native_refusal=dict(result_sha256=fail['result_sha256'],probe_lift_m=probe['delta_m'],
            settling_samples=len(t['payload_settling_events'][-1]['observations']),planned_suffix=t['native_suffix_motion_names'],
            model_applied=False,refused_joint=m[1],position_m=float(m[2]),velocity_m_s=float(m[3]),
            speed_limit_m_s=float(m[4]),position_change_from_calibration_m=abs(prior-float(m[2])),
            strict_shutdown=r['shutdown_health_verified'],observer_teardown=r['observer_teardown']['state']))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('runs',type=Path);p.add_argument('out',type=Path)
    a=p.parse_args();atomic(a.out,audit(a.runs));print(a.out)

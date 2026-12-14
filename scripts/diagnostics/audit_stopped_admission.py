"""Regrade reached and unrun start-admission slots without creating motion."""
import argparse
from math import degrees
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from audit_ranked_pregrasp_pair import audit,read,require,sha
from replay_certified_carry_pair import ROOT,model_parameters
from panda_manipulation.resumable_experiment import atomic
from panda_manipulation.stopped_prefix_probe import load,readback


def review(root,fk_dir):
    spec=read(root/'plan.json');commit=spec['runtime']['source_commit']
    sha256=spec['fixture_sha256'];report={}
    sys.path.insert(0,str(fk_dir.resolve()))
    import endpoint_fk
    for case in ('stock','effort'):
        folder=root/case;capture=folder/'ranked'
        if not folder.exists():
            report[case]=dict(state='UNRUN');continue
        command=spec['commands'][case]
        fixture=load(Path(command[command.index('--stopped-prefix-file')+1]),sha256)
        result=read(capture/'result.json');task=result['pipeline_result'];cfg=read(capture/'experiment_config.json')
        bound=audit(folder,commit,'obstacle.center_tall_barrier.01',ranked_only=True,input_dir=root/'input')
        grade=readback(task,fixture,sha256);live=read(folder/'grade.json')
        require(all(live[k]==v for k,v in grade.items()) and live['result_sha256']==sha(capture/'result.json')
                and live['snapshot_id']==bound['snapshot_id'] and result['strict_shutdown_verified'],'slot grade differs')
        r=dict(state='ADMITTED' if grade['admitted'] else 'REFUSED',reached=grade['reached'],
               reason=grade['reason'],result_sha256=live['result_sha256'],snapshot_id=live['snapshot_id'],
               carry_commanded=False,physical_state=result['final_state'])
        report[case]=r
        if spec.get('controller_clock_sha256'):
            sdk=result['selected_sensor_runtime'];clock=cfg['controller_clock_diagnostic']
            require(sdk['verified'] and sdk['files_unchanged'] and clock['sha256']==spec['controller_clock_sha256']
                    and sdk['observed_sdk']['diagnostic_maps']['sha256']==clock['sha256']
                    and sdk['observed_sdk']['diagnostic_maps']['mapped_paths']==[clock['library']],'clock mapping differs')
            r['mapped_clock_sha256']=clock['sha256']
        if grade['reached']:
            rec=task['calibrated_suffix_audit']['stopped_prefix_probe']
            if case=='stock':
                from panda_manipulation.shared_hand_execution import readback_errors
                errors=readback_errors(task,scope='stopped_prefix_hold')
            else:
                from panda_manipulation.hand_effort_readback import python_readback_errors
                errors=python_readback_errors(task,held_probe=True)
            require(not errors,'; '.join(errors))
            current=rec['checks'][0]['anchor']
            fk=endpoint_fk.EndpointFk(model_parameters(task['start_scene_admission'],cfg)['robot_description'])
            a,b=[np.asarray(fk.pose(q[:7])) for q in (fixture['joint_positions'],current['feedback']['positions'])]
            r.update(first_check=grade['checks'][0],hand_translation_m=float(np.linalg.norm(a[:3]-b[:3])),
                     hand_rotation_deg=degrees((Rotation.from_quat(a[3:])*Rotation.from_quat(b[3:]).inv()).magnitude()),
                     hand_commands_replayed=True)
            from panda_manipulation.attachment_calibration import rotation_distance
            from panda_manipulation.execution_scene_readback import _snapshot
            from math import dist
            search,=[s for s in task['open_reverse_branch_audits'] if s.get('success') and s['candidate_id']==task['selected_grasp_candidate_id']]
            nominal=search['candidate']['object_in_hand_pose']
            held=_snapshot(current['source_expected'])[3].as_dict()
            r.update(held_vs_nominal_mm=1000*dist([held['position'][k] for k in 'xyz'],[nominal['position'][k] for k in 'xyz']),
                     held_vs_nominal_deg=degrees(rotation_distance(nominal,held)))
            if grade['admitted']:r['live_guard']=rec['guard']
        if case=='effort':
            h=task['hand_effort_runtime']
            r.update(effort_events=[e['kind'] for e in h['events']],held_ff_n=h['holding_feedforward_n'],
                     sampled_controller_states=h['sampled_controller_states'],max_observed_output_n=h['maximum_observed_command_output_n'],
                     reserved=h['configuration']['reservation_applied'],restored=h['configuration']['restoration_applied'],
                     contact_force_measured=h['contact_force_measured'])
    if report['effort']['state']!='UNRUN':
        require(report['stock']['state']=='ADMITTED' and report['stock']['snapshot_id']==report['effort']['snapshot_id'],
                'effort slot not bound to admitted stock input')
    return dict(cases=report,commit=commit,fixture_sha256=sha256,prefix_executions=0,qualification=False)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--fk-build',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists() or not a.output.resolve().is_relative_to(ROOT/'artifacts/runs'):p.error('new output required')
    result=review(a.root,a.fk_build);atomic(a.output,result)
    print({k:(v['state'],v.get('reason')) for k,v in result['cases'].items()})

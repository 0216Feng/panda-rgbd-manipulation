"""Transaction readback fixtures, not a successful physical refresh."""
from copy import deepcopy
from math import dist,radians
import pytest
from test_native_payload_calibration import full_executed_result
from panda_manipulation.native_calibration_refresh import POLICY,project
from panda_manipulation.native_payload_calibration import readback_errors
from panda_manipulation.attachment_calibration import rotation_distance
from panda_manipulation.geometry import Quaternion,quaternion_from_euler,quaternion_multiply
from panda_manipulation.computation_budget import ComputationBudget
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'scripts'))
import run_mtc_gazebo_smoke as collector


def fixture():
    result=full_executed_result();prior=deepcopy(result['native_payload_calibration'])
    current=result['native_payload_calibration'];current['sample']['sequence']+=2
    current['sample']['received_monotonic_s']=3.;current['sampled_monotonic_s']=3.05
    sample=deepcopy(prior['sample']);sample['sequence']+=1;sample['received_monotonic_s']=2.09
    q=quaternion_multiply(quaternion_from_euler(0.,0.,radians(2.)),Quaternion(**sample['pose']['orientation']))
    sample['pose']['orientation']=q.as_dict()
    rejection=dict(event='native_calibration_stability_rejected',checkpoint='after_suffix_plan',verified=False,
        diagnostic_policy='native_calibration_stability_observation_v1',stage='calibrated attachment',reference_sequence=prior['sample']['sequence'],
        reference=deepcopy(prior['sample']),reference_feedback=deepcopy(prior['feedback']),sample=sample,
        observed_monotonic_s=2.1,feedback=deepcopy(prior['feedback']),maximum_translation_delta_m=.002,
        maximum_orientation_delta_rad=radians(1.),translation_delta_m=dist(
            [prior['sample']['pose']['position'][k] for k in 'xyz'],[sample['pose']['position'][k] for k in 'xyz']),
        orientation_delta_rad=rotation_distance(prior['sample']['pose'],sample['pose']),
        reason='calibration payload moved or rotated during the transaction')
    clock=[2.];budget=ComputationBudget(clock=lambda:clock[0]);budget.start();clock[0]=2.11
    remaining=budget.admit('native_calibration_refresh');clock[0]=4.;budget.finish(True)
    result['computation_budget']=budget.snapshot()
    refresh=dict(event='native_calibration_refresh',policy=POLICY,attempt=1,checkpoint='after_suffix_plan',
        model_applied=False,controller_commanded=False,suffix_discarded=True,at=2.12,budget_admitted_at=2.11,
        remaining_budget_s=remaining,prior_measurement=prior,prior_suffix_metrics=deepcopy(result['native_suffix_metrics']),
        prior_suffix_samples=100,prior_suffix_planning_s=.02,prior_suffix_planning_budget_s=39.,
        prior_suffix_motion_names=deepcopy(result['native_suffix_motion_names']),prior_suffix_geometry=deepcopy(result['native_suffix_geometry']))
    result.update(native_calibration_refresh_policy=POLICY,native_calibration_refresh_count=1)
    result['native_suffix_planning_budget_s']=35.
    result['execution_events']=[rejection,refresh]+result['execution_events']
    return result


def test_all_rejected_evidence_is_validated_before_accepted_transaction_projection():
    result=fixture();before=deepcopy(result)
    projected,prior=project(result)
    assert result==before and len(prior)==1
    assert len(projected['execution_events'])==len(result['execution_events'])-2
    assert readback_errors(result), 'old/default admission must reject a refresh'
    # Current FK timestamps in this projection fixture were deliberately not regenerated.
    assert readback_errors(result,allow_refresh=True), 'projection alone must not bypass full measurement proof'


@pytest.mark.parametrize('fault',('count','repeat','after_apply','commanded','not_discarded','stale','robot','budget',
    'new_sample','geometry','metrics','command_before_confirmation','reason','missing_rejection','reference_id','boolean_delta','prior_quality','prior_coverage','later_robot'))
def test_invalid_refresh_never_erases_the_failure(fault):
    result=fixture();rejection,refresh=result['execution_events'][:2]
    if fault=='count':result['native_calibration_refresh_count']=True
    elif fault=='repeat':result['execution_events'].insert(2,deepcopy(refresh))
    elif fault=='after_apply':refresh['model_applied']=True
    elif fault=='commanded':refresh['controller_commanded']=True
    elif fault=='not_discarded':refresh['suffix_discarded']=False
    elif fault=='stale':rejection['observed_monotonic_s']=2.5
    elif fault=='robot':rejection['feedback']['positions'][0]+=.1
    elif fault=='budget':refresh['remaining_budget_s']=40.
    elif fault=='new_sample':result['native_payload_calibration']['sample']['sequence']=rejection['sample']['sequence']
    elif fault=='geometry':refresh['prior_suffix_geometry'][0]['travel_m']=.1
    elif fault=='metrics':refresh['prior_suffix_metrics']['completed']=False
    elif fault=='command_before_confirmation':result['execution_events'].insert(2,dict(event='controller_command'))
    elif fault=='reason':rejection['reason']='stale feedback'
    elif fault=='reference_id':rejection['reference_sequence']=True
    elif fault=='boolean_delta':rejection['translation_delta_m']=False
    elif fault=='prior_quality':refresh['prior_suffix_metrics']['place_error_m']=.1
    elif fault=='prior_coverage':refresh['prior_suffix_metrics']['direct_transfer_sample_count']=0
    elif fault=='later_robot':
        result['native_payload_calibration']['feedback']['positions'][0]=.0009
        result['execution_events'][2]['feedback']['positions'][0]=.0015
    else:result['execution_events'].pop(0)
    with pytest.raises((ValueError,KeyError,TypeError)):project(result)


def test_opt_in_without_any_rejection_uses_the_entire_original_readback():
    result=full_executed_result();result.update(native_calibration_refresh_policy=POLICY,native_calibration_refresh_count=0)
    assert readback_errors(result)
    assert readback_errors(result,allow_refresh=True)==[]


def test_complete_refreshed_measurement_and_suffix_replay_can_pass_without_hiding_rejection():
    result=fixture();measurement=result['native_payload_calibration'];fk=measurement['fk_sampling']
    for key in ('started_monotonic_s','completed_monotonic_s','joint_received_monotonic_s'):fk[key]+=1.
    for key in ('request_stamp_ns','ros_now_ns'):fk[key]+=1000000000
    if 'stamp_ns' in measurement['feedback']:measurement['feedback']['stamp_ns']+=1000000000
    for event in result['execution_events']:
        if event.get('event')=='native_calibration_stability':
            event['observed_monotonic_s']+=1.
            event['reference_sequence']=measurement['sample']['sequence']
            event['sample']=deepcopy(measurement['sample'])
            event['sample']['received_monotonic_s']=event['observed_monotonic_s']-.01
    before=deepcopy(result)
    assert readback_errors(result,allow_refresh=True)==[]
    assert result==before and result['execution_events'][0]['verified'] is False
    result['native_suffix_planning_budget_s']=40.
    assert readback_errors(result,allow_refresh=True)


@pytest.mark.parametrize('fault',('numeric','clearance','cancel','force','debug'))
def test_collector_refuses_unguarded_refresh_before_any_process(tmp_path,monkeypatch,capsys,fault):
    args=['collector','--output-dir',str(tmp_path/'output'),'--native-calibration-refresh-policy',POLICY,
        '--native-payload-calibration-policy','native_measured_attachment_pose_suffix_v2',
        '--payload-settling-policy','shared_payload_settling_reset_v2',
        '--computation-budget-policy','shared_task_computation_budget_v1',
        '--numeric-limits-policy','shared_planning_numeric_limits_v1',
        '--command-clearance-policy','phase_world_clearance_v1','--native-services','--require-clean-shutdown',
        '--owned-execute-trajectory','--observe-home-feedback','--observe-physical-trace']
    if fault in ('numeric','clearance'):
        key='--numeric-limits-policy' if fault=='numeric' else '--command-clearance-policy'
        args[args.index(key)+1]='none'
    elif fault=='cancel':args+=['--probe-arm-cancellation']
    elif fault=='force':args+=['--native-probe-force-profile','probe_down_8n_v1']
    else:args+=['--debug-gazebo']
    monkeypatch.setattr(sys,'argv',args)
    monkeypatch.setattr(collector.subprocess,'Popen',lambda *a,**kw:pytest.fail('unexpected process'))
    with pytest.raises(SystemExit) as error:collector.main()
    assert error.value.code==2 and 'refresh is an explicit guarded' in capsys.readouterr().err


def test_default_launch_does_not_enable_refresh_but_explicit_flag_reaches_native_launch():
    default=collector.launch_command(Path('/unit'))
    assert not any(v.startswith('native_calibration_refresh_policy:=') for v in default)
    enabled=collector.launch_command(Path('/unit'),native_calibration_refresh_policy=POLICY)
    assert enabled.count('native_calibration_refresh_policy:='+POLICY)==1

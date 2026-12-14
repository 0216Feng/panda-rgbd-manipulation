"""Early failure observation fixtures; never physical stop or successful tasks."""
from copy import deepcopy
from hashlib import sha256
import gzip
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import pytest
from archived_inputs import original as private_fixture

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'scripts'))
import run_mtc_gazebo_smoke as native


def payload():
    return dict(planning_framework='moveit_task_constructor',task_profile='manipulation',final_state='FAILED',
        execute_task_requested=True,execution_performed=False,execution_stage='',executed_stage_names=[],
        execution_events=[],controller_client_history=[],controller_client_creations=dict(arm=0,hand=0),
        failure_reason='unit pre-command refusal')


def log(value=None,code=1,pid=123,label='mtc_manipulation_smoke-16'):
    text=json.dumps(value or payload(),separators=(',',':'))
    return (f'[INFO] [{label}]: process started with pid [{pid}]\n'
            f'[{label}] [ERROR] [1.0] [mtc_plan_smoke]: {text}\n'
            f"[ERROR] [{label}]: process has died [pid {pid}, exit code {code}, cmd 'unit fixture'].\n")


def normal_args():
    return NS(native_services=True,require_clean_shutdown=True,debug_move_group=False,debug_native_task=False,debug_gazebo=False,
        probe_hand_cancellation=False,probe_arm_cancellation=False,native_source_fault_profile='none',
        native_probe_force_profile='none',computation_budget_fault_profile='none')


def test_only_failed_owned_precommand_payload_can_observe_early_completion():
    value=payload();receipt=native.owned_precommand_failure(log(value),value)
    assert receipt['policy']==native.EARLY_FAILURE_POLICY
    assert receipt['started_pid']==receipt['exit_pid']==123 and receipt['exit_code']==1
    assert receipt['payload_sha256']==sha256(json.dumps(value,sort_keys=True).encode()).hexdigest()
    assert receipt['task_failure_promoted'] is receipt['physical_success_inferred'] is receipt['clean_exit_inferred'] is False
    assert receipt['failure_reason']==value['failure_reason']


@pytest.mark.parametrize('fault',['success','missing_stage','performed','arm_client','bool_client','hand_client','client_history',
    'events','stages','execution_stage','not_requested','not_manipulation','other_framework'])
def test_started_command_or_unbound_payload_cannot_shortcut_observers(fault):
    value=payload()
    if fault=='success':value['final_state']='SUCCESS'
    elif fault=='missing_stage':value.pop('execution_stage')
    elif fault=='performed':value['execution_performed']=True
    elif fault=='arm_client':value['controller_client_creations']['arm']=1
    elif fault=='bool_client':value['controller_client_creations']['arm']=False
    elif fault=='hand_client':value['controller_client_creations']['hand']=1
    elif fault=='client_history':value['controller_client_history']=[{'goal':'unit'}]
    elif fault=='events':value['execution_events']=[{'event':'command'}]
    elif fault=='stages':value['executed_stage_names']=['open gripper']
    elif fault=='execution_stage':value['execution_stage']='move to pick'
    elif fault=='not_requested':value['execute_task_requested']=False
    elif fault=='not_manipulation':value['task_profile']='single_goal'
    else:value['planning_framework']='unowned'
    assert native.owned_precommand_failure(log(value),value) is None


@pytest.mark.parametrize('fault',['wrong_pid','wrong_label','no_exit','clean_exit','zero_exit','duplicate_start','duplicate_exit',
    'wrong_payload','other_payload_owner','duplicate_payload','malformed_json','nonfinite_json','command_marker'])
def test_ownership_exit_and_exact_payload_evidence_are_mandatory(fault):
    value=payload();text=log(value)
    if fault=='wrong_pid':text=text.replace('has died [pid 123','has died [pid 456')
    elif fault=='wrong_label':text=text.replace('[ERROR] [mtc_manipulation_smoke-16]','[ERROR] [mtc_manipulation_smoke-17]')
    elif fault=='no_exit':text='\n'.join(text.splitlines()[:-1])
    elif fault=='clean_exit':text+='[INFO] [mtc_manipulation_smoke-16]: process has finished cleanly [pid 123]\n'
    elif fault=='zero_exit':text=log(value,code=0)
    elif fault=='duplicate_start':text+='[INFO] [mtc_manipulation_smoke-17]: process started with pid [456]\n'
    elif fault=='duplicate_exit':text+=text.splitlines()[-1]+'\n'
    elif fault=='wrong_payload':text=log(dict(value,failure_reason='another result'))
    elif fault=='other_payload_owner':text=text.replace('[mtc_manipulation_smoke-16] [ERROR]','[another_node-16] [ERROR]')
    elif fault=='duplicate_payload':text+=text.splitlines()[1]+'\n'
    elif fault=='malformed_json':text=text.replace('"final_state":"FAILED"','"final_state":broken')
    elif fault=='nonfinite_json':
        value['unit_nonfinite']=float('nan');text=log(value)
    else:text+='[panda_hand_controller]: Received new action goal\n'
    assert native.owned_precommand_failure(text,value) is None


@pytest.mark.parametrize('field,value',[
    ('native_services',False),('require_clean_shutdown',False),('debug_move_group',True),('debug_native_task',True),
    ('debug_gazebo',True),('probe_hand_cancellation',True),('probe_arm_cancellation',True),
    ('native_source_fault_profile','source_timeout_v1'),('native_probe_force_profile','probe_down_8n_v1'),
    ('computation_budget_fault_profile','pre_command_delay_41s_v1')])
def test_expected_fault_and_debugger_modes_keep_original_observation_path(field,value):
    args=normal_args();assert native.early_failure_observation_supported(args)
    setattr(args,field,value);assert not native.early_failure_observation_supported(args)


def test_retained_real_startup_failure_matches_without_regrading_the_cohort():
    base=private_fixture('random_regression_20261018/evidence/cohort/captures/random.negative_y.02.native')
    result=json.loads((base/'result.json').read_text())
    text=gzip.decompress((base/'launch.log.gz').read_bytes()).decode()
    before=deepcopy(result['native_result'])
    receipt=native.owned_precommand_failure(text,result['native_result'])
    assert receipt is not None and receipt['exit_code']==1
    assert receipt['failure_reason']=='controlled target provenance or exact position differs'
    assert result['native_result']==before and result['final_state']=='FAILED'
    assert result['physical_execution_state']!='SUCCESS'


def test_main_only_reads_failure_logs_after_failed_topic_and_keeps_all_existing_cleanup():
    source=(ROOT/'scripts/run_mtc_gazebo_smoke.py').read_text()
    assert "if result.get('final_state')=='FAILED' and early_failure_observation_supported(args):" in source
    assert "receipt=owned_precommand_failure(live_log.read_text(),result)" in source
    assert "'early_native_failure': early_native_failure" in source
    assert "service=stop_gazebo_service" in source or 'stop_gazebo_service(environment' in source
    assert 'wait_native_terminal_exit(live_log' in source and 'stop_owned_group(process' in source

from copy import deepcopy
from pathlib import Path
import pytest
from panda_manipulation.node_action_client_lifetime import POLICY,ENDPOINTS,native_readback_errors

ROOT=Path(__file__).resolve().parents[3]

def record(slots=('hand','arm','arm','hand')):
    history=[];events=[];seen=set()
    for index,slot in enumerate(slots,1):
        stage='stage_'+str(index)
        event=dict(event='action_client_lifetime',stage=stage,policy=POLICY,slot=slot,action_name=ENDPOINTS[slot],
            creation_count=1,dispatch_sequence=index,reused=slot in seen)
        seen.add(slot);history.append(event)
        names=['panda_finger_joint1','panda_finger_joint2'] if slot=='hand' else [f'panda_joint{i}' for i in range(1,8)]
        events.extend([dict(event='controller_command',stage=stage,joint_names=names),deepcopy(event)])
    return dict(controller_client_lifetime_policy=POLICY,controller_client_creations={k:int(k in seen) for k in ENDPOINTS},
        controller_client_history=history,execution_events=events)

def test_actual_command_reuse_is_bound_to_one_node_lifetime():
    assert native_readback_errors(record())==[]

def test_recovery_window_reuses_clients_from_earlier_node_history():
    value=record();value['execution_events']=value['execution_events'][4:]
    assert native_readback_errors(value)==[]

def test_cancel_probe_may_use_only_the_hand_without_inventing_arm_creation():
    value=record(('hand',))
    assert native_readback_errors(value,complete=False)==[]
    assert native_readback_errors(value)

@pytest.mark.parametrize('damage',['policy','count','bool_count','second_creation','reused','sequence','endpoint',
    'slot','order','stage','missing','history','empty','too_many'])
def test_rejects_unbound_lifetime_or_dispatch_evidence(damage):
    value=record()
    if damage=='policy':value['controller_client_lifetime_policy']='unknown'
    elif damage=='count':value['controller_client_creations']['arm']=2
    elif damage=='bool_count':value['controller_client_creations']['arm']=True
    elif damage=='second_creation':value['controller_client_history'][2]['creation_count']=2
    elif damage=='reused':value['controller_client_history'][2]['reused']=False
    elif damage=='sequence':value['controller_client_history'][2]['dispatch_sequence']=1
    elif damage=='endpoint':value['controller_client_history'][0]['action_name']='/other'
    elif damage=='slot':value['controller_client_history'][0]['slot']='unknown'
    elif damage=='order':value['execution_events'].reverse()
    elif damage=='stage':value['execution_events'][1]['stage']='different'
    elif damage=='missing':value['execution_events'].pop()
    elif damage=='history':value['controller_client_history'].pop()
    elif damage=='empty':value['controller_client_history']=[]
    else:value['controller_client_history']*=33
    assert native_readback_errors(value)

def test_production_holds_clients_until_after_the_executor_has_stopped():
    source=(ROOT/'src/panda_manipulation_cpp/src/mtc_manipulation_smoke.cpp').read_text()
    sender=source.split('  void send_controller_goal(',1)[1].split('  panda_manipulation_cpp::RecoveryPoseSample physical_sample',1)[0]
    assert 'create_client<Action>' not in sender
    assert 'arm_action_client_.get(shared_from_this(), action_name)' in sender
    assert 'hand_action_client_.get(shared_from_this(), action_name)' in sender
    main=source.split('int main(',1)[1]
    loop=main.split('  for (;;) {\n',1)[1].split('\n  }\n  rclcpp::shutdown();',1)[0]
    steps=('auto node = std::make_shared<MtcManipulationSmoke>', 'executor.add_node(node);',
           'std::thread spin(', 'node->run();', 'executor.cancel();', 'spin.join();',
           'executor.remove_node(node);', 'if (!node->clock_restart_requested())',
           'recovery.start_replacement(')
    indices=[loop.index(step) for step in steps]
    assert indices==sorted(set(indices))
    before_remove=loop[:indices[6]]
    assert not any(exit_early in before_remove for exit_early in (
        'node.reset(', 'spin.detach(', 'return ', 'continue;', 'break;'))
    reset=source.split('  void reset_recovery_attempt(',1)[1].split('  void execute_native_recovery',1)[0]
    assert 'controller_client_history_.clear' not in reset

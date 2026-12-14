"""Real local ROS actions, not Gazebo/physical-stop certification."""
from threading import Thread,Event
from time import monotonic,sleep
from uuid import uuid4
import pytest
import rclpy
from rclpy.action import ActionClient,ActionServer,CancelResponse,GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock,ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.task import Future
from rclpy.node import Node
from rclpy.parameter import Parameter
from moveit_msgs.action import ExecuteTrajectory
from panda_manipulation.arm_action_deadlines import ArmActionExecution
from panda_manipulation.computation_budget import ComputationBudget,ClientProxy,readback_errors


@pytest.mark.parametrize('mode',['success','reject','late_accept','result_timeout','loaded_transfer_drift'])
def test_real_owned_action_transport_with_paused_ros_time(mode):
    context=Context();rclpy.init(context=context)
    server_node=Node('arm_deadline_server',context=context)
    node=Node('arm_deadline_client',context=context,parameter_overrides=[Parameter('use_sim_time',value=True)])
    name='/arm_deadline_'+uuid4().hex;goals=[];cancels=[];executed=[];completed=[];outcomes=[]
    def goal_callback(request):
        goals.append(request)
        if mode=='late_accept':sleep(5.2)
        return GoalResponse.REJECT if mode=='reject' else GoalResponse.ACCEPT
    def cancel_callback(handle):
        cancels.append(list(handle.goal_id.uuid));return CancelResponse.ACCEPT
    async def execute_callback(handle):
        executed.append(True);deadline=monotonic()+75.
        if mode in ('late_accept','result_timeout','loaded_transfer_drift'):
            future=Future(executor=server_executor)
            def ready():
                if handle.is_cancel_requested or monotonic()>=deadline:
                    timer.cancel();server_node.destroy_timer(timer);future.set_result(True)
            timer=server_node.create_timer(.01,ready,clock=Clock(clock_type=ClockType.STEADY_TIME))
            await future
        result=ExecuteTrajectory.Result()
        if handle.is_cancel_requested:handle.canceled();result.error_code.val=-7
        else:handle.succeed();result.error_code.val=1
        completed.append(True);return result
    server=ActionServer(server_node,ExecuteTrajectory,name,execute_callback,goal_callback=goal_callback,
        cancel_callback=cancel_callback,callback_group=ReentrantCallbackGroup())
    client=ActionClient(node,ExecuteTrajectory,name)
    server_executor=SingleThreadedExecutor(context=context);server_executor.add_node(server_node)
    executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    stopping=Event()
    def spin(owner):
        while not stopping.is_set():owner.spin_once(timeout_sec=.02)
    threads=[Thread(target=spin,args=(server_executor,)),Thread(target=spin,args=(executor,))]
    for thread in threads:thread.start()
    try:
        assert client.wait_for_server(timeout_sec=5.)
        node.active=True;node.computation_budget=ComputationBudget();node.computation_budget.start()
        transfer_watch=None
        if mode=='loaded_transfer_drift':
            from test_loaded_transfer_watch import context as watch_context, sample
            from panda_manipulation.loaded_transfer_watch import TransferWatch
            transfer_watch=TransferWatch(watch_context(),
                lambda seq:sample(seq+1,monotonic(),yaw=3. if seq else 0.),lambda:True,monotonic)
            transfer_watch.prepare()
        watch=ArmActionExecution(node,ClientProxy(client,node,name,'controller'),ExecuteTrajectory.Goal(),name,'transport',
            lambda handle:None,lambda result:outcomes.append('SUCCESS'),lambda reason:outcomes.append(reason),
            Clock(clock_type=ClockType.STEADY_TIME),transfer_watch=transfer_watch)
        watch.start();deadline=monotonic()+72.
        while not watch.finished and monotonic()<deadline:sleep(.02)
        assert watch.finished and len(outcomes)==1 and len(goals)==1
        assert node.get_clock().now().nanoseconds==0
        if mode=='success':
            assert outcomes==['SUCCESS'] and not cancels
            node.computation_budget.finish(True);assert not readback_errors(node.computation_budget.snapshot())
        elif mode=='reject':
            assert outcomes==['arm goal rejected'] and not cancels and not executed
        elif mode=='late_accept':
            assert outcomes==['arm goal acceptance timed out'] and watch.stop_unconfirmed
            deadline=monotonic()+3.
            while not cancels and monotonic()<deadline:sleep(.02)
            assert len(cancels)==1 and watch.record['cancellation'] is None
        elif mode=='loaded_transfer_drift':
            assert outcomes==['loaded transfer watch: drift'] and cancels==[watch.record['goal_uuid']]
            assert watch.record['cancellation']['verified'] and watch.record['cancellation']['terminal_status']==5
            assert watch.record['cancellation']['physical_stop_verified'] is False
            assert watch.record['loaded_transfer_watch']['samples'][-1]['passed'] is False
        else:
            assert outcomes==['arm result timed out'] and len(cancels)==1
            assert watch.record['cancellation']['verified'] and not watch.stop_unconfirmed
            assert cancels==[watch.record['goal_uuid']]
            assert watch.record['cancellation']['terminal_status']==5
            assert monotonic()-watch.record['accepted_monotonic_s']>=60.
            node.computation_budget.finish(False)
            assert not readback_errors(node.computation_budget.snapshot(),success=False)
        if mode!='reject':
            deadline=monotonic()+3.
            while not completed and monotonic()<deadline:sleep(.02)
            assert completed==[True]
    finally:
        stopping.set()
        for thread in threads:thread.join(timeout=10.)
        assert all(not thread.is_alive() for thread in threads)
        executor.shutdown(timeout_sec=5.);server_executor.shutdown(timeout_sec=5.)
        client.destroy();server.destroy();node.destroy_node();server_node.destroy_node();context.try_shutdown()
        assert all(not thread.is_alive() for thread in threads)

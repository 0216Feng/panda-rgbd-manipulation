"""Real isolated ROS services/actions, not Gazebo or physical grasp evidence."""
import json
import os
from pathlib import Path
import subprocess
import sys
from threading import Event, Thread
from time import monotonic, sleep
from uuid import uuid4

import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionServer, GoalResponse
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from panda_manipulation.gazebo_gripper_smoke_test import FINGER_JOINTS, startup_readback_errors


@pytest.mark.parametrize('mode', ['delayed_active', 'never_active', 'late_service', 'no_service', 'stale_open', 'reject_after_active', 'paused_no_feedback'])
def test_visible_action_server_does_not_dispatch_until_active_controller_reply(mode, tmp_path):
    context = Context(); domain = 160 + os.getpid() % 40
    rclpy.init(context=context, domain_id=domain)
    node = Node('hand_startup_fixture_' + uuid4().hex, context=context)
    prefix = '/hand_startup_' + uuid4().hex
    state = dict(first_query=None, activated_at=None, positions=[.04, .04], frozen=mode == 'paused_no_feedback')
    queries, goals, payloads = [], [], []
    publisher = node.create_publisher(JointState, prefix + '/joints', 10)

    def publish():
        if state['frozen']:return
        value = JointState(); value.name = FINGER_JOINTS[:]; value.position = state['positions']
        value.header.stamp = node.get_clock().now().to_msg(); publisher.publish(value)
        if mode == 'stale_open' and state['positions'] == [.015, .015]:state['frozen'] = True

    def query(request, response):
        now = monotonic()
        if state['first_query'] is None:state['first_query'] = now
        if mode == 'late_service':sleep(1.2)
        active = mode in ('delayed_active', 'stale_open', 'reject_after_active') and now - state['first_query'] >= .5 or mode in ('late_service', 'paused_no_feedback')
        if active and state['activated_at'] is None:state['activated_at'] = monotonic()
        lifecycle = 'active' if active else 'unconfigured'
        queries.append(dict(at=monotonic(), state=lifecycle))
        response.controller = [ControllerState(name='panda_hand_controller', state=lifecycle)]
        return response

    def accept(request):
        active = state['activated_at'] is not None
        goals.append(dict(at=monotonic(), active=active, positions=list(request.trajectory.points[-1].positions)))
        return GoalResponse.ACCEPT if active and mode != 'reject_after_active' else GoalResponse.REJECT

    def execute(handle):
        state['positions'] = list(handle.request.trajectory.points[-1].positions)
        handle.succeed(); result = FollowJointTrajectory.Result(); result.error_code = 0
        return result

    server = ActionServer(node, FollowJointTrajectory, prefix + '/action', execute, goal_callback=accept)
    service = None if mode == 'no_service' else node.create_service(ListControllers, prefix + '/controllers', query)
    timer = node.create_timer(.02, publish)
    from std_msgs.msg import String
    subscription = node.create_subscription(String, prefix + '/result', lambda value: payloads.append(json.loads(value.data)), 10)
    executor = SingleThreadedExecutor(context=context); executor.add_node(node)
    stopping = Event(); thread_errors = []

    def spin():
        try:
            while not stopping.is_set():executor.spin_once(timeout_sec=.02)
        except Exception as error:thread_errors.append(repr(error))

    thread = Thread(target=spin); thread.start()
    environment = os.environ.copy(); environment['ROS_DOMAIN_ID'] = str(domain)
    # Leave discovery time before exercising the unchanged one-second query timeout.
    timeout = 8. if mode in ('delayed_active', 'stale_open', 'reject_after_active', 'late_service') else 2.
    command = [sys.executable, '-m', 'panda_manipulation.gazebo_gripper_smoke_test', '--ros-args',
        '-p', 'action_name:=' + prefix + '/action', '-p', 'controller_manager_service:=' + prefix + '/controllers',
        '-p', 'server_timeout_s:=' + str(timeout), '-r', '/joint_states:=' + prefix + '/joints',
        '-r', '/gazebo_gripper_result:=' + prefix + '/result']
    if mode == 'paused_no_feedback':command += ['-p', 'use_sim_time:=true']
    process = None
    try:
        process = subprocess.Popen(command, env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        output, _ = process.communicate(timeout=15.)
        (tmp_path / 'child.log').write_text(output)
        # The log is the fallback when a last publication races process teardown.
        if not payloads:
            for line in output.splitlines():
                if '{"final_state"' in line:payloads.append(json.loads(line[line.index('{"final_state"'):]))
        assert process.returncode == 0 and payloads, output
        result = payloads[-1]
        assert not thread_errors
        if mode == 'delayed_active':
            assert result['final_state'] == 'SUCCESS', output
            assert len(goals) == 2 and all(goal['active'] for goal in goals)
            assert goals[0]['positions'] == [.015, .015] and goals[1]['positions'] == [.04, .04]
            assert state['activated_at'] <= goals[0]['at']
            assert any(value['state'] == 'unconfigured' for value in queries)
            assert any(value['state'] == 'active' for value in queries)
            assert not startup_readback_errors(result['startup_admission'], result['phases'][0])
        elif mode in ('stale_open', 'reject_after_active'):
            assert result['final_state'] == 'FAILED' and len(goals) == 1 and goals[0]['active'], output
            assert len(result['phases']) == 1 and not startup_readback_errors(result['startup_admission'], result['phases'][0])
            if mode == 'stale_open':assert 'open dispatch feedback' in result['reason']
            else:assert result['reason'] == 'hand controller rejected close goal' and result['phases'][0]['accepted'] is False
        else:
            assert result['final_state'] == 'FAILED' and goals == [], output
            assert result['phases'] == [] and result['startup_admission'] is None
            assert 'timed out waiting for active hand controller' in result['reason']
            if mode == 'late_service':
                assert state['first_query'] is not None and result['controller_query_count'] > 0
                assert 'controller query timed out' in result['controller_query_errors']
            if mode == 'paused_no_feedback':assert result['ros_clock_now_ns'] == 0 and result['feedback_clock_scope'] == 'simulation_and_receipt'
        (tmp_path / 'transport.json').write_text(json.dumps(dict(mode=mode, queries=queries, goals=goals, result=result), indent=2) + '\n')
    finally:
        if process is not None and process.poll() is None:
            process.kill(); process.wait(timeout=5.)
        stopping.set(); thread.join(timeout=5.)
        assert not thread.is_alive()
        executor.shutdown(timeout_sec=5.); server.destroy()
        node.destroy_timer(timer); node.destroy_subscription(subscription)
        if service is not None:node.destroy_service(service)
        node.destroy_node(); context.try_shutdown()

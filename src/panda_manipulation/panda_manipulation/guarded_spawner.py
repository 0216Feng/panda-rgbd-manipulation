"""ROS adapter for guarded serial Gazebo controller startup."""

import argparse
import json
import sys
import time

import rclpy
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from .reconcile_start import CONTROLLER_TYPES, LOAD_POLICY, ControllerState, StartupRefused, start_controller


DISCOVERY_S = 30.
RPC_S = 10.
SWITCH_S = 5.


class Transport:
    def __init__(self, node, manager):
        self.node = node
        self.read_client = node.create_client(ListControllers, f'{manager}/list_controllers')
        self.load_client = node.create_client(LoadController, f'{manager}/load_controller')
        self.configure_client = node.create_client(ConfigureController, f'{manager}/configure_controller')
        self.activate_client = node.create_client(SwitchController, f'{manager}/switch_controller')

    def wait_for_manager(self):
        if not self.read_client.wait_for_service(timeout_sec=DISCOVERY_S):
            raise StartupRefused('controller manager did not become available')

    def rpc(self, client, message):
        deadline = time.monotonic()+RPC_S
        if not client.wait_for_service(timeout_sec=RPC_S):
            raise StartupRefused(f'{client.srv_name}: service unavailable before dispatch')
        remaining = deadline-time.monotonic()
        if remaining <= 0.:
            raise StartupRefused(f'{client.srv_name}: budget exhausted before dispatch')
        future = client.call_async(message)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=max(0., deadline-time.monotonic()))
        if future.done() and not future.cancelled():
            response = future.result()
            # An observed rejection is still a rejection, not uncertain delivery.
            if time.monotonic() <= deadline or getattr(response, 'ok', None) is False:
                return response
            return None
        client.remove_pending_request(future)
        future.cancel()
        # This does not roll back a server-side mutation; only load is reconciled by readback.
        return None

    def read(self):
        response = self.rpc(self.read_client, ListControllers.Request())
        if response is None:
            return None
        return [ControllerState(row.name,row.type,row.state) for row in response.controller]

    def load(self, name):
        response = self.rpc(self.load_client, LoadController.Request(name=name))
        return response.ok if response is not None else None

    def configure(self, name):
        response = self.rpc(self.configure_client, ConfigureController.Request(name=name))
        return response.ok if response is not None else None

    def activate(self, name):
        request = SwitchController.Request()
        request.activate_controllers = [name]
        request.deactivate_controllers = []
        request.strictness = request.STRICT
        request.activate_asap = False
        request.timeout = Duration(seconds=SWITCH_S).to_msg()
        response = self.rpc(self.activate_client, request)
        return response.ok if response is not None else None


def main(argv=None):
    raw = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('controller', choices=tuple(CONTROLLER_TYPES))
    parser.add_argument('--controller-manager', default='/controller_manager', choices=['/controller_manager'])
    args = parser.parse_args(remove_ros_args(args=raw)[1:])
    rclpy.init(args=raw)
    node = Node('spawner_'+args.controller)
    try:
        service = Transport(node,args.controller_manager)
        service.wait_for_manager()
        kind = CONTROLLER_TYPES[args.controller]
        disposition = start_controller(args.controller,kind,read=service.read,load=service.load,
                                       configure=service.configure,activate=service.activate)
        node.get_logger().info('PANDA_CONTROLLER_START ' + json.dumps(dict(policy=LOAD_POLICY,
            name=args.controller, type=kind, load_disposition=disposition, load_dispatches=1,
            verified_active=True),sort_keys=True))
        node.get_logger().info('Configured and activated '+args.controller)
        return 0
    except (StartupRefused, RuntimeError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

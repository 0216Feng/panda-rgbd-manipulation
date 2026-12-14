import unittest
from types import SimpleNamespace
from unittest.mock import patch

from controller_manager_msgs.msg import ControllerState as RosControllerState
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from rclpy.task import Future

from panda_manipulation import guarded_spawner as spawner


class Client:
    def __init__(self, name, callback):
        self.srv_name = name
        self.callback = callback
        self.messages = []
        self.removed = []

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        self.messages.append(request)
        return self.callback(request)

    def remove_pending_request(self, future):
        self.removed.append(future)


class AdapterRegression(unittest.TestCase):
    def test_applied_load_with_no_reply_then_verified_active(self):
        name = 'joint_state_broadcaster'
        memory = {'state': None}
        actions = []

        def read(_request):
            actions.append('read')
            result = ListControllers.Response()
            if memory['state'] is not None:
                result.controller = [RosControllerState(name=name, type=spawner.CONTROLLER_TYPES[name], state=memory['state'])]
            future = Future()
            future.set_result(result)
            return future

        def mutation(label, new_state, response):
            def invoke(request):
                if label=='activate':
                    self.assertEqual(request.activate_controllers,[name])
                    self.assertEqual(request.deactivate_controllers,[])
                    self.assertEqual(request.strictness,SwitchController.Request.STRICT)
                    self.assertFalse(request.activate_asap)
                    self.assertEqual(request.timeout.sec,5)
                else:
                    self.assertEqual(request.name,name)
                actions.append(label)
                memory['state'] = new_state
                future = Future()
                if response is not None:
                    future.set_result(response)
                return future
            return invoke

        clients = {
            ListControllers:Client('list',read),
            LoadController:Client('load',mutation('load','unconfigured',None)),
            ConfigureController:Client('configure',mutation('configure','inactive',ConfigureController.Response(ok=True))),
            SwitchController:Client('switch',mutation('activate','active',SwitchController.Response(ok=True))),
        }
        node=SimpleNamespace(create_client=lambda type_,name:clients[type_])
        transport=spawner.Transport(node,'/controller_manager')
        transport.wait_for_manager()
        with patch.object(spawner.rclpy,'spin_until_future_complete'):
            answer=spawner.start_controller(name,spawner.CONTROLLER_TYPES[name],read=transport.read,load=transport.load,
                                            configure=transport.configure,activate=transport.activate)
        self.assertEqual(answer,'confirmed_unconfigured_after_missing_reply')
        self.assertEqual(actions,['read','load','read','configure','read','activate','read'])
        self.assertEqual(len(clients[LoadController].removed),1)
        self.assertTrue(clients[LoadController].removed[0].cancelled())


if __name__ == '__main__':
    unittest.main()

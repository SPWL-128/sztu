#!/usr/bin/env python3
"""Start and verify simulation controllers without depending on the CLI daemon."""
import argparse
import time

import rclpy
from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from std_srvs.srv import Empty


def controller_names():
    return ['joint_state_broadcaster'] + [
        f'{leg}_{joint}_controller'
        for leg in ('FL', 'FR', 'RL', 'RR')
        for joint in ('hip', 'thigh', 'calf')
    ]


class Startup:
    def __init__(self, node, robot, timeout):
        self.node = node
        self.manager = f'/{robot}_gazebo/controller_manager'
        self.deadline = time.monotonic() + timeout
        self.clients = {}

    def remaining(self):
        remaining = self.deadline - time.monotonic()
        if remaining <= 0 or not rclpy.ok():
            raise RuntimeError('Timed out waiting for active simulation controllers')
        return remaining

    def request(self, service_type, path, request):
        if path not in self.clients:
            self.clients[path] = self.node.create_client(service_type, path)
        client = self.clients[path]
        while not client.wait_for_service(timeout_sec=min(0.5, self.remaining())):
            self.remaining()
        return client.call_async(request)

    def finish(self, future):
        while not future.done():
            rclpy.spin_once(self.node, timeout_sec=min(0.1, self.remaining()))
        result = future.result()
        if result is None:
            raise RuntimeError('Controller service returned no result')
        return result

    def call(self, service_type, path, request):
        return self.finish(self.request(service_type, path, request))

    def states(self):
        result = self.call(ListControllers, self.manager + '/list_controllers', ListControllers.Request())
        return {controller.name: controller.state for controller in result.controller}

    def wait_active(self):
        while True:
            states = self.states()
            if all(states.get(name) == 'active' for name in controller_names()):
                self.node.get_logger().info('All 12 joint controllers and joint_state_broadcaster are active.')
                return
            rclpy.spin_once(self.node, timeout_sec=min(0.2, self.remaining()))

    def start(self):
        states = self.states()
        for name in controller_names():
            if name not in states:
                request = LoadController.Request()
                request.name = name
                if not self.call(LoadController, self.manager + '/load_controller', request).ok:
                    raise RuntimeError(f'Failed to load {name}')
            if states.get(name) not in ('inactive', 'active'):
                request = ConfigureController.Request()
                request.name = name
                if not self.call(ConfigureController, self.manager + '/configure_controller', request).ok:
                    raise RuntimeError(f'Failed to configure {name}')

        request = SwitchController.Request()
        request.activate_controllers = [name for name in controller_names() if states.get(name) != 'active']
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = 10
        # Group activation completes in the physics update loop. Do not wait
        # for its response until Gazebo has been unpaused.
        switch = None
        if request.activate_controllers:
            switch = self.request(SwitchController, self.manager + '/switch_controller', request)
        self.call(Empty, '/unpause_physics', Empty.Request())
        if switch is not None and not self.finish(switch).ok:
            raise RuntimeError('Failed to activate the joint controller group')
        self.wait_active()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', default='a1')
    parser.add_argument('--timeout', type=float, default=120.0)
    parser.add_argument('--wait-only', action='store_true')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = rclpy.create_node('controller_readiness' if args.wait_only else 'controller_startup')
    try:
        startup = Startup(node, args.robot, args.timeout)
        if args.wait_only:
            startup.wait_active()
        else:
            startup.start()
        return 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

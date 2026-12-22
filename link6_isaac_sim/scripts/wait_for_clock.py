#!/usr/bin/env python3
# Copyright (c) 2026 Kinova inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Exit when the simulation is running, i.e. when it publishes /clock."""

import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy._rclpy_pybind11 import RCLError
from rosgraph_msgs.msg import Clock


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_clock')
    received = []
    node.create_subscription(Clock, '/clock', received.append, qos_profile_sensor_data)
    node.get_logger().info(
        'Waiting for Isaac Sim. This can take several minutes the first time it runs.')
    try:
        while not received:
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        return 1  # the launch was stopped
    node.get_logger().info('The simulation is running.')
    return 0


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
# Copyright 2026 Clearpath Robotics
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

"""Launch test for Clearpath filter lifecycle behavior."""

import pathlib
import sys

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch_testing.legacy import LaunchTestService


def generate_launch_description():
    params_file = pathlib.Path(__file__).resolve().parent / 'test_filter_lifecycle.yaml'
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='test_filter_lifecycle',
        output='screen',
        parameters=[str(params_file)],
    )
    return LaunchDescription([ekf_node])


def main(argv=sys.argv[1:]):
    launch_description = generate_launch_description()
    test_executable = ExecuteProcess(
        cmd=[
            get_package_prefix('robot_localization') +
            '/lib/robot_localization/test_filter_lifecycle'
        ],
        output='screen',
    )
    launch_test = LaunchTestService()
    launch_test.add_test_action(launch_description, test_executable)
    launch_service = LaunchService(argv=argv)
    launch_service.include_launch_description(launch_description)
    return launch_test.run(launch_service)


if __name__ == '__main__':
    sys.exit(main())

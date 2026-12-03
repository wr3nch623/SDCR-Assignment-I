# Copyright 2023 ros2_control Development Team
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

from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration, PathSubstitution


def generate_launch_description():
    robot_description_params = {
            "robot_description": ParameterValue(
                Command([
                    "xacro ",
                    PathSubstitution(FindPackageShare("sdcr"))
                    / "urdf"
                    / "complete_scene.urdf.xacro",
                ]),
                value_type=str,
            ),
        }
    return LaunchDescription(
        [
            Node(
                package="sdcr",
                executable="send_trajectory",
                name="send_trajectory_node",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command([
                                FindExecutable(name="xacro"),
                                " ",
                                PathJoinSubstitution([
                                    FindPackageShare("sdcr"),
                                    "urdf",
                                    "complete_scene.urdf.xacro",
                                ]),
                            ]),
                            value_type=str,
                        ),
                    }
                ],
            )
        ]
    )
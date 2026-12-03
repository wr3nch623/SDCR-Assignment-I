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
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    controller_yaml = PathSubstitution(FindPackageShare("sdcr")) / "config" / "r6robot_config.yaml"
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
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Start RViz2 automatically with this launch file.",
            ),
            # Control node
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[controller_yaml, robot_description_params],
                remappings=[("~/robot_description", "/robot_description"), ("/cartesian_compliance_controller/ft_sensor_wrench", "/sensone_broadcaster/wrench"),
                    ("/motion_control_handle/target_frame", "/cartesian_compliance_controller/target_frame"),
                ],
                output="both",
            ),
            # robot_state_publisher with robot_description from xacro
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="both",
                parameters=[
                    {
                        "robot_description": ParameterValue(
                            Command(["xacro ", PathSubstitution(FindPackageShare("sdcr")) 
                            / "urdf" 
                            / "complete_scene.urdf.xacro"]),
                            value_type=str,
)
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=[
                    "-d",
                    PathSubstitution(FindPackageShare("sdcr"))
                    / "rviz"
                    / "view_robot.rviz",
                ],
                condition=IfCondition(LaunchConfiguration("gui")),
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                name="position_controller_spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "arm_position_controller",
                    "sensone_broadcaster",
                    "motion_control_handle",
                    "--activate-as-group",
                    "--switch-timeout", "30",
                    "--service-call-timeout", "45",
                    "--param-file",
                    controller_yaml,
                ],
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                name="fzi_spawner",
                arguments=["cartesian_compliance_controller", "--param-file", controller_yaml, "--inactive"],
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                name="velocity_controller_spawner",
                arguments=[
                    "arm_velocity_controller",
                    "--inactive",
                    "--param-file",
                    controller_yaml,
                ],
            ),
            
            
        ]
    )
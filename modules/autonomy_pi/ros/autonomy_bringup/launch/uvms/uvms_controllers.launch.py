# Copyright 2026, Evan Palmer
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config = PathJoinSubstitution(
        [FindPackageShare("autonomy_description"), "config", "uvms"]
    )
    controllers_file = PathJoinSubstitution([config, "controllers.yaml"])
    coordinator_file = PathJoinSubstitution([config, "coordinator.yaml"])

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[controllers_file],
    )

    controller_coordinator = Node(
        package="controller_coordinator",
        executable="controller_coordinator",
        parameters=[coordinator_file],
    )

    spawner_args = [
        "--controller-manager",
        "controller_manager",
        "--controller-manager-timeout",
        "120",
        "--switch-timeout",
        "100",
        "--param-file",
        controllers_file,
    ]

    # this only reads the joint states, so it can run before the system is activated. we need
    # it to be active for the manipulator transforms to be published
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", *spawner_args],
    )

    # load the controllers in order from the lowest level to the highest level. these are left
    # inactive so that they can be activated by the controller coordinator
    vehicle_state = "/vehicle/odometry/filtered"
    vehicle_controller = "adaptive_integral_terminal_sliding_mode_controller"
    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            *[f"thruster{i + 1}_controller" for i in range(8)],
            "thruster_allocation_matrix_controller",
            vehicle_controller,
            "whole_body_controller",
            "tcp_position_controller",
            *spawner_args,
            "--inactive",
            "--controller-ros-args",
            f"-r {vehicle_controller}/system_state:={vehicle_state}",
            "--controller-ros-args",
            f"-r whole_body_controller/vehicle_state:={vehicle_state}",
        ],
    )

    delay_controller_spawner_after_joint_state_broadcaster_spawner = (
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[controller_spawner],
            )
        )
    )

    return LaunchDescription(
        [
            controller_manager,
            controller_coordinator,
            joint_state_broadcaster_spawner,
            delay_controller_spawner_after_joint_state_broadcaster_spawner,
        ]
    )

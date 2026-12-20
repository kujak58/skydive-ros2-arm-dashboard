"""Start one reBot Arm B601-DM driver (arm and stock gripper).

    ros2 launch skydive_b601_driver arm.launch.py config:=/path/b601_dm.yaml \
        port:=/dev/serial/by-id/...
    ros2 launch skydive_b601_driver arm.launch.py config:=/path/b601_dm.yaml mock:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("config", description="arm YAML (skydive_b601 format)"),
        DeclareLaunchArgument(
            "port", default_value="", description="adapter; empty: the saved one, else none yet"
        ),
        DeclareLaunchArgument(
            "port_file", default_value="", description="where the last port is kept ('' = nowhere)"
        ),
        DeclareLaunchArgument("mock", default_value="false"),
        DeclareLaunchArgument(
            "offsets_file", default_value="", description="zeros set on the arm ('' = not kept)"
        ),
        DeclareLaunchArgument(
            "urdf", default_value="", description="URDF for the self-collision check ('' = none)"
        ),
        DeclareLaunchArgument(
            "sag_correction", default_value="false", description="check where the arm sags to"
        ),
        DeclareLaunchArgument(
            "wrist_stabilize",
            default_value="true",
            description="joint4 keeps the gripper's pitch while joint2/3 catch up",
        ),
        DeclareLaunchArgument("enable_torque_on_start", default_value="false"),
        DeclareLaunchArgument(
            "mock_start_pose", default_value="", description="mock only: start in this YAML pose"
        ),
        DeclareLaunchArgument("namespace", default_value="b601"),
        DeclareLaunchArgument(
            "params",
            default_value=PathJoinSubstitution(
                [FindPackageShare("skydive_b601_driver"), "config", "arm.params.yaml"]
            ),
        ),
    ]
    node = Node(
        package="skydive_b601_driver",
        executable="arm_node",
        name="skydive_b601_driver",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        emulate_tty=True,
        # Time for shutdown_pose before launch escalates to SIGTERM (which
        # skips the move but still turns torque off) and SIGKILL.
        sigterm_timeout="30",
        sigkill_timeout="10",
        parameters=[
            LaunchConfiguration("params"),
            {
                "config": LaunchConfiguration("config"),
                "port": LaunchConfiguration("port"),
                "port_file": LaunchConfiguration("port_file"),
                "offsets_file": LaunchConfiguration("offsets_file"),
                "mock": LaunchConfiguration("mock"),
                "urdf": LaunchConfiguration("urdf"),
                "sag_correction": LaunchConfiguration("sag_correction"),
                "wrist_stabilize": LaunchConfiguration("wrist_stabilize"),
                "mock_start_pose": LaunchConfiguration("mock_start_pose"),
                "enable_torque_on_start": LaunchConfiguration("enable_torque_on_start"),
            },
        ],
    )
    return LaunchDescription([*args, node])

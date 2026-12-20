"""The B601-DM with the Skydive dashboard: the driver, robot_state_publisher
(TF), the Cartesian jog, rosbridge (WebSocket), web_video_server (camera
streams), the dashboard's web server, and cameras.

    ros2 launch skydive_b601_bringup bringup.launch.py [port:=/dev/serial/by-id/...]
    ros2 launch skydive_b601_bringup bringup.launch.py mock:=true sim_cameras:=true

Then open http://<host>:9080 . Ports: dashboard 9080, video 9081, rosbridge 9090.

arm_config and urdf default to $SKYDIVE_ARM_CONFIG and $SKYDIVE_URDF (set in
the Docker image). Without a URDF there is no TF, jog or simulated camera.
Seeed's URDF refers to package://rebotarm_bringup meshes; that package need
not be built when the URDF sits in a folder of that name (a plain clone).

cameras: USB cameras are started from the dashboard (SETTINGS) and kept for the
next start; cameras:=/dev/video0,/dev/video2 starts these instead. Published as
/camera0/image_raw, ... (camera_manager).
sim_cameras: the arm drawn from joint_states (/sim_camera/{side,top,front}).

Torque stays off at start unless enable_torque_on_start:=true.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _state_publisher(context):
    from skydive_b601 import ArmConfig
    from skydive_b601.description import load_arm_urdf

    urdf_path = LaunchConfiguration("urdf").perform(context)
    if not urdf_path:
        print("[bringup] no urdf: robot_state_publisher not started")
        return []
    config = ArmConfig.load(LaunchConfiguration("arm_config").perform(context))
    # The arm joints move; the gripper shows as the URDF's fingers, which the
    # driver publishes from it. Everything else is fixed.
    moving = [n for n in config.joint_names if n not in config.force_pos_joints]
    moving += ["finger_left", "finger_right"]
    urdf = load_arm_urdf(urdf_path, moving)
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=LaunchConfiguration("namespace"),
            output="screen",
            parameters=[{"robot_description": urdf}],
        )
    ]


def _jog_and_sim(context):
    urdf = LaunchConfiguration("urdf").perform(context)
    if not urdf:
        print("[bringup] no urdf: no jog and no simulated cameras")
        return []
    params = {
        "config": LaunchConfiguration("arm_config"),
        "urdf": urdf,
        "sag_correction": LaunchConfiguration("sag_correction"),
    }
    namespace = LaunchConfiguration("namespace").perform(context)
    return [
        Node(
            package="skydive_b601_dashboard",
            executable="jog_node",
            namespace=namespace,
            output="screen",
            parameters=[params],
            condition=IfCondition(LaunchConfiguration("dashboard")),
        ),
        Node(
            package="skydive_b601_dashboard",
            executable="sim_camera_node",
            namespace="sim_camera",
            output="screen",
            parameters=[{**params, "joint_states": f"/{namespace.strip('/')}/joint_states"}],
            condition=IfCondition(LaunchConfiguration("sim_cameras")),
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    arg = LaunchConfiguration
    args = [
        DeclareLaunchArgument(
            "arm_config",
            default_value=EnvironmentVariable("SKYDIVE_ARM_CONFIG", default_value=""),
            description="arm YAML (skydive_b601 format)",
        ),
        DeclareLaunchArgument(
            "urdf",
            default_value=EnvironmentVariable("SKYDIVE_URDF", default_value=""),
            description="Seeed's ReBot_Arm_DM.urdf; empty: no robot_state_publisher",
        ),
        DeclareLaunchArgument(
            "sag_correction",
            default_value="false",
            description="B601-DM (recommended there): plan, show and check the tool where the "
            "arm sags to under its weight (skydive_b601.sag)",
        ),
        DeclareLaunchArgument(
            "wrist_stabilize",
            default_value="true",
            description="the wrist (joint4) keeps the gripper's pitch while joint2/3, "
            "carrying the arm's weight, catch up with their goals",
        ),
        DeclareLaunchArgument(
            "control_mode",
            default_value="easy",
            description="the dashboard's jog buttons: easy (forward/left/up along the arm, "
            "tilt and twist of the gripper) or traditional (base axes, roll/pitch/yaw)",
        ),
        DeclareLaunchArgument(
            "port",
            default_value="",
            description="USB-CAN adapter; empty: the last one used, else choose it in SETTINGS",
        ),
        DeclareLaunchArgument(
            "port_file",
            default_value=EnvironmentVariable("SKYDIVE_PORT_FILE", default_value=""),
            description="where the last port is kept",
        ),
        DeclareLaunchArgument(
            "offsets_file",
            default_value=EnvironmentVariable("SKYDIVE_OFFSETS_FILE", default_value=""),
            description="where zeros set on the arm are kept ('' = not kept)",
        ),
        DeclareLaunchArgument("mock", default_value="false", description="simulated arm"),
        DeclareLaunchArgument("mock_start_pose", default_value=""),
        DeclareLaunchArgument("enable_torque_on_start", default_value="false"),
        DeclareLaunchArgument("namespace", default_value="b601"),
        DeclareLaunchArgument("rosbridge", default_value="true"),
        DeclareLaunchArgument("rosbridge_port", default_value="9090"),
        DeclareLaunchArgument("dashboard", default_value="true", description="web page and jog"),
        DeclareLaunchArgument("dashboard_port", default_value="9080"),
        DeclareLaunchArgument("video_port", default_value="9081"),
        DeclareLaunchArgument("sim_cameras", default_value="false"),
        DeclareLaunchArgument(
            "cameras",
            default_value="",
            description="/dev/video0,/dev/video2; empty: the saved ones",
        ),
        DeclareLaunchArgument(
            "camera_file",
            default_value=EnvironmentVariable("SKYDIVE_CAMERA_FILE", default_value=""),
            description="where the cameras chosen in the dashboard are kept",
        ),
        DeclareLaunchArgument(
            "address",
            default_value="",
            description="interface rosbridge and the page listen on; empty: all (LAN, Tailscale)",
        ),
    ]
    driver = GroupAction(
        [
            IncludeLaunchDescription(
                PathJoinSubstitution(
                    [FindPackageShare("skydive_b601_driver"), "launch", "arm.launch.py"]
                ),
                launch_arguments={
                    "config": arg("arm_config"),
                    "port": arg("port"),
                    "port_file": arg("port_file"),
                    "offsets_file": arg("offsets_file"),
                    "mock": arg("mock"),
                    "urdf": arg("urdf"),
                    "sag_correction": arg("sag_correction"),
                    "wrist_stabilize": arg("wrist_stabilize"),
                    "namespace": arg("namespace"),
                    "mock_start_pose": arg("mock_start_pose"),
                    "enable_torque_on_start": arg("enable_torque_on_start"),
                }.items(),
            )
        ],
        scoped=True,
    )
    rosbridge = [
        Node(
            package="rosbridge_server",
            executable="rosbridge_websocket",
            name="rosbridge_websocket",
            output="screen",
            parameters=[{"port": arg("rosbridge_port"), "address": arg("address")}],
            condition=IfCondition(arg("rosbridge")),
        ),
        # Lists topics, services and parameters for the browser
        Node(
            package="rosapi",
            executable="rosapi_node",
            name="rosapi",
            output="screen",
            condition=IfCondition(arg("rosbridge")),
        ),
    ]
    dashboard = [
        Node(
            package="skydive_b601_dashboard",
            executable="web_server",
            arguments=[
                "--port",
                arg("dashboard_port"),
                "--address",
                arg("address"),
                "--control-mode",
                arg("control_mode"),
            ],  # fmt: skip
            output="screen",
            condition=IfCondition(arg("dashboard")),
        ),
        # Camera topics as MJPEG over HTTP for the page's <img>
        Node(
            package="web_video_server",
            executable="web_video_server",
            output="screen",
            parameters=[{"port": arg("video_port")}],
            condition=IfCondition(arg("dashboard")),
        ),
    ]
    # USB cameras, started and stopped from the dashboard
    cameras = Node(
        package="skydive_b601_dashboard",
        executable="camera_manager",
        output="screen",
        parameters=[{"cameras": arg("cameras"), "state_file": arg("camera_file")}],
    )
    return LaunchDescription(
        [
            *args,
            driver,
            OpaqueFunction(function=_state_publisher),
            OpaqueFunction(function=_jog_and_sim),
            cameras,
            *rosbridge,
            *dashboard,
        ]
    )

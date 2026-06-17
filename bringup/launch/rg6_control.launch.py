import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory("onrobot_rg6_hardware")

    # ── Launch arguments ──────────────────────────────────────────────────
    ip_arg = DeclareLaunchArgument(
        "ip", default_value="192.168.1.1",
        description="IP address of the OnRobot Compute Box")
    port_arg = DeclareLaunchArgument(
        "port", default_value="502",
        description="Modbus TCP port")
    slave_id_arg = DeclareLaunchArgument(
        "slave_id", default_value="65",
        description="Modbus slave / unit ID")
    force_arg = DeclareLaunchArgument(
        "target_force", default_value="40",
        description="Default grip force in Newtons")

    ip            = LaunchConfiguration("ip")
    port          = LaunchConfiguration("port")
    slave_id      = LaunchConfiguration("slave_id")
    target_force  = LaunchConfiguration("target_force")

    # ── robot_description from xacro ─────────────────────────────────────
    xacro_file = os.path.join(pkg, "description", "urdf", "rg6_standalone.urdf.xacro")
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        xacro_file,
        " ip:=",           ip,
        " port:=",         port,
        " slave_id:=",     slave_id,
        " target_force:=", target_force,
    ])
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    controllers_yaml = os.path.join(pkg, "config", "rg6_controllers.yaml")

    # ── Nodes ─────────────────────────────────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers_yaml],
        output="screen",
    )

    spawn_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    spawn_gripper = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager"],
    )

    # Spawn gripper controller only after joint_state_broadcaster is active
    gripper_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_jsb,
            on_exit=[spawn_gripper],
        )
    )

    return LaunchDescription([
        ip_arg,
        port_arg,
        slave_id_arg,
        force_arg,
        robot_state_publisher,
        ros2_control_node,
        spawn_jsb,
        gripper_after_jsb,
    ])

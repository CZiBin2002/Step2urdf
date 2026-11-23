from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(__file__).parent.parent
    urdf = share / "urdf" / "scene.urdf"
    if not urdf.is_file():
        urdf = share / "urdf" / "robot.urdf"
    description = urdf.read_text(encoding="utf-8")
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(description, value_type=str)}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share / "config" / "display.rviz")]),
    ])

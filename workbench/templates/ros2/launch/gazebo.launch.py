import json
import shlex
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_simulation(context):
    share = Path(__file__).parent.parent
    configuration = json.loads((share / "config" / "simulation.json").read_text(encoding="utf-8"))
    description = xacro.process_file(str(share / "urdf" / "simulation.urdf.xacro")).toxml()
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    arguments = ["-r"]
    if not gui:
        arguments.append("-s")
        if configuration["camera"]:
            arguments.append("--headless-rendering")
    arguments.append(str(share / "worlds" / "workbench.sdf"))
    gazebo = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"
    pose = configuration["spawn_pose"]
    spawn_arguments = ["-world", "step2urdf", "-name", configuration["robot"], "-topic", "/robot_description"]
    for flag, value in zip(("-x", "-y", "-z", "-R", "-P", "-Y"), pose):
        spawn_arguments.extend([flag, str(value)])
    spawn = Node(package="ros_gz_sim", executable="create", arguments=spawn_arguments, output="screen")

    def after_spawn(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Gazebo could not spawn the robot."))]
        if not configuration["controllers"]:
            return []
        return [Node(package="controller_manager", executable="spawner", output="screen",
                     arguments=[*configuration["controllers"], "--controller-manager", "/controller_manager",
                                "--controller-manager-timeout", "60", "--switch-timeout", "30",
                                "--activate-as-group"])]

    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo)),
                                 launch_arguments={"gz_args": shlex.join(arguments), "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(description, value_type=str), "use_sim_time": True}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(share / "config" / "bridge.yaml")}]),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=after_spawn)),
        spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=start_simulation),
    ])

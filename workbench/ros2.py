"""Build installable ROS 2 Jazzy / Gazebo Harmonic description packages."""
from __future__ import annotations

import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from .model import frame, hierarchy, identifier, tensor, xyz_rpy, zero_coordinates
from .scene import create_scene_layout, create_scene_urdf, create_world, scene_objects, scene_spawn_transform
from .scene_assets import write_scene_assets

TEMPLATES = Path(__file__).parent / "templates" / "ros2"


def ros2_package_name(name):
    base = re.sub(r"_+", "_", identifier(name).lower()).strip("_")
    if base[0].isdigit():
        base = f"robot_{base}"
    return f"{base}_description"


def check_ros2_project(project):
    errors = []
    warnings = []
    if any(identifier(link.name) == "world" for link in project.links):
        errors.append("ROS 2 仿真使用 world 作为世界坐标系。请修改同名 Link。")
    try:
        zero_coordinates(project)
    except ValueError as error:
        errors.append(str(error))

    joints = {joint.id: joint for joint in project.joints}
    drive = project.diff_drive
    if drive is not None:
        wheel_ids = drive.left_joints + drive.right_joints
        if project.fixed_base:
            errors.append("差速驱动需要自由底座。")
        if len(drive.left_joints) != len(drive.right_joints):
            errors.append("差速驱动的左右轮数量必须相同。")
        if len(set(wheel_ids)) != len(wheel_ids):
            errors.append("左右轮关节不能重复。")
        for key in dict.fromkeys(wheel_ids):
            joint = joints.get(key)
            if joint is None or joint.type != "continuous" or joint.mimic is not None:
                errors.append(f"差速驱动关节 {joint.name if joint else key} 必须是独立的连续旋转关节。")

    estimated_mass = [link.name for link in project.links if link.mass is None and link.parts]
    if estimated_mass:
        warnings.append("按 Link 密度估算质量：" + "、".join(estimated_mass) + "。")
    estimated_inertia = [link.name for link in project.links if link.inertia is None and link.parts]
    if estimated_inertia:
        warnings.append("按几何估算惯量：" + "、".join(estimated_inertia) + "。")
    default_limits = [joint.name for joint in project.joints if joint.type != "fixed"
                      and joint.mimic is None and (joint.effort, joint.velocity) == (25, 3)]
    if default_limits:
        warnings.append("以下关节的力或力矩及速度上限为工作台默认值，请核对执行器规格：" + "、".join(default_limits) + "。")
    return errors, warnings


def inspect_ros2_description(model, archive, package_name, fixed_base):
    errors = []
    warnings = []
    rigid_parent = {joint.find("child").get("link"): joint.find("parent").get("link")
                    for joint in model.findall("joint") if joint.get("type") == "fixed"}

    def rigid_body(name):
        while name in rigid_parent:
            name = rigid_parent[name]
        return name

    links = model.findall("link")
    collision_bodies = {rigid_body(link.get("name")) for link in links if link.find("collision") is not None}
    motion_bodies = {joint.find("child").get("link")
                     for joint in model.findall("joint") if joint.get("type") != "fixed"}
    if not fixed_base:
        children = {child.get("link") for child in model.findall("joint/child")}
        motion_bodies.update(link.get("name") for link in links if link.get("name") not in children)
    for name in sorted(motion_bodies - collision_bodies):
        errors.append(f"运动刚体 {name} 缺少碰撞体。可为此 Link 或与其固定相连的 Link 配置碰撞体。")

    physical_links = set()
    for link in links:
        mass = link.find("inertial/mass")
        if mass is None:
            continue
        name = link.get("name")
        inertia = link.find("inertial/inertia")
        values = tuple(float(inertia.get(key)) for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
        if np.isfinite(values).all() and 0 < float(mass.get("value")) < np.inf:
            principal = np.linalg.eigvalsh(tensor(values))
            if principal[0] > 0 and principal[2] <= sum(principal[:2]) * (1 + 1e-8):
                physical_links.add(name)
                continue
        errors.append(f"Link {name} 的导出质量或惯量无效。")
    for name in sorted(motion_bodies - physical_links):
        errors.append(f"运动 Link {name} 缺少有效质量和惯量。")

    root = f"package://{package_name}/"
    for mesh in model.findall(".//mesh"):
        uri = mesh.get("filename", "")
        if not uri.startswith(root):
            errors.append(f"网格 URI 不属于导出的 ROS 2 包：{uri}")
            continue
        asset = archive.getinfo(f"{package_name}/{uri.removeprefix(root)}")
        if asset.file_size < 134:  # Binary STL header plus one triangle.
            errors.append(f"网格为空：{uri}")

    collision_count = len(model.findall(".//collision"))
    if collision_count > 128:
        warnings.append(f"模型有 {collision_count} 个碰撞体。请在 Gazebo 中实测性能，并优先简化底座和外壳。")
    return errors, warnings


def xml_bytes(root):
    ET.indent(root)
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


def package_manifest(name, dependencies):
    node = ET.Element("package", format="3")
    for tag, value in (("name", name), ("version", "0.0.1"),
                       ("description", "Robot description and Gazebo simulation exported by Step2URDF.")):
        ET.SubElement(node, tag).text = value
    ET.SubElement(node, "maintainer", email="maintainer@example.com").text = "Robot package maintainer"
    ET.SubElement(node, "license").text = "NOASSERTION"
    ET.SubElement(node, "buildtool_depend").text = "ament_cmake"
    for dependency in sorted(dependencies):
        ET.SubElement(node, "exec_depend").text = dependency
    export = ET.SubElement(node, "export")
    ET.SubElement(export, "build_type").text = "ament_cmake"
    ET.SubElement(export, "gazebo_ros", gazebo_model_path="${prefix}/..")
    return xml_bytes(node)


def xml_parameter(node, name, value):
    ET.SubElement(node, "param", name=name).text = str(value)


def controller_configuration(project, simulation, package):
    movable = [joint for joint in project.joints if joint.type != "fixed"]
    if not movable:
        return {}, [], []

    drive = project.diff_drive
    id_to_name = {joint.id: identifier(joint.name) for joint in movable}
    wheels = set(drive.left_joints + drive.right_joints) if drive is not None else set()
    trajectory = []
    control = ET.SubElement(simulation, "ros2_control", name="GazeboSimSystem", type="system")
    ET.SubElement(ET.SubElement(control, "hardware"), "plugin").text = "gz_ros2_control/GazeboSimSystem"
    initial = zero_coordinates(project)
    for joint in movable:
        name = id_to_name[joint.id]
        node = ET.SubElement(control, "joint", name=name)
        if joint.mimic is None:
            interface = "velocity" if joint.id in wheels else "position"
            command = ET.SubElement(node, "command_interface", name=interface)
            if interface == "velocity":
                xml_parameter(command, "min", -joint.velocity)
                xml_parameter(command, "max", joint.velocity)
            else:
                trajectory.append(name)
                if joint.type != "continuous":
                    xml_parameter(command, "min", joint.lower)
                    xml_parameter(command, "max", joint.upper)
        position = ET.SubElement(node, "state_interface", name="position")
        xml_parameter(position, "initial_value", initial[joint.id])
        ET.SubElement(node, "state_interface", name="velocity")

    manager = {"update_rate": 100, "use_sim_time": True,
               "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"}}
    controllers = {"controller_manager": {"ros__parameters": manager}}
    spawners = ["joint_state_broadcaster"]
    dependencies = ["controller_manager", "gz_ros2_control", "joint_state_broadcaster"]
    if trajectory:
        manager["joint_trajectory_controller"] = {"type": "joint_trajectory_controller/JointTrajectoryController"}
        controllers["joint_trajectory_controller"] = {"ros__parameters": {
            "joints": trajectory, "command_interfaces": ["position"], "state_interfaces": ["position", "velocity"],
        }}
        dependencies.append("joint_trajectory_controller")
        spawners.append("joint_trajectory_controller")
    if drive is not None:
        root, _, _ = hierarchy(project)
        manager["diff_drive_controller"] = {"type": "diff_drive_controller/DiffDriveController"}
        controllers["diff_drive_controller"] = {"ros__parameters": {
            "left_wheel_names": [id_to_name[key] for key in drive.left_joints],
            "right_wheel_names": [id_to_name[key] for key in drive.right_joints],
            "wheel_separation": drive.wheel_separation, "wheel_radius": drive.wheel_radius,
            "base_frame_id": identifier(root.name), "enable_odom_tf": True,
        }}
        dependencies.append("diff_drive_controller")
        spawners.append("diff_drive_controller")

    gazebo = ET.SubElement(simulation, "gazebo")
    plugin = ET.SubElement(gazebo, "plugin", filename="libgz_ros2_control-system.so",
                           name="gz_ros2_control::GazeboSimROS2ControlPlugin")
    ET.SubElement(plugin, "parameters").text = f"$(find {package})/config/controllers.yaml"
    return controllers, spawners, dependencies


def bridge_configuration(model):
    def bridge(gz_topic, ros_type, gz_type, ros_topic=None):
        return {"ros_topic_name": ros_topic or gz_topic, "gz_topic_name": gz_topic,
                "ros_type_name": ros_type, "gz_type_name": f"gz.msgs.{gz_type}", "direction": "GZ_TO_ROS"}

    bridges = [bridge("/world/step2urdf/clock", "rosgraph_msgs/msg/Clock", "Clock", "/clock")]
    for sensor in model.findall("gazebo/sensor"):
        topic = sensor.findtext("topic")
        if sensor.get("type") == "camera":
            bridges.append(bridge(topic, "sensor_msgs/msg/Image", "Image"))
            bridges.append(bridge(sensor.findtext("camera/camera_info_topic"),
                                  "sensor_msgs/msg/CameraInfo", "CameraInfo"))
        elif sensor.get("type") == "imu":
            bridges.append(bridge(topic, "sensor_msgs/msg/Imu", "IMU"))
    return bridges


def add_ros2_package(archive, name, project, model, urdf, warnings, scene_assets):
    robot_name = model.get("name")
    root, _, transforms = hierarchy(project)
    spawn = scene_spawn_transform(project, transforms[root.id])
    xyz, rpy = xyz_rpy(spawn)
    pose = [0.0] * 6 if project.fixed_base else [*xyz, *rpy]
    simulation = ET.Element("robot", name=robot_name, attrib={"xmlns:xacro": "http://www.ros.org/wiki/xacro"})
    ET.SubElement(simulation, "xacro:include", filename="robot.urdf")
    controllers, spawners, control_dependencies = controller_configuration(project, simulation, name)
    bridges = bridge_configuration(model)
    scene = project.scene
    fixed_frame = "world" if project.fixed_base or scene is not None else identifier(root.name)

    dependencies = {"ament_index_python", "launch", "launch_ros", "robot_state_publisher", "rosgraph_msgs",
                    "joint_state_publisher_gui", "rviz2", "xacro", "ros_gz_sim", "ros_gz_bridge",
                    *control_dependencies}
    if len(bridges) > 1:
        dependencies.add("sensor_msgs")

    def write(path, data):
        archive.writestr(f"{name}/{path}", data)

    write("package.xml", package_manifest(name, dependencies))
    write("CMakeLists.txt", f"""cmake_minimum_required(VERSION 3.8)
project({name})
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf launch config worlds DESTINATION share/${{PROJECT_NAME}})
install(DIRECTORY meshes DESTINATION share/${{PROJECT_NAME}} OPTIONAL)
ament_package()
""")
    write("urdf/robot.urdf", urdf)
    write("urdf/simulation.urdf.xacro", xml_bytes(simulation))
    world = (TEMPLATES / "worlds/workbench.sdf").read_bytes()
    if scene is not None:
        reserved = {"world", robot_name, *(link.get("name") for link in model.findall("link"))}
        items = list(scene_objects(scene, reserved))
        assets = write_scene_assets(archive, name, scene, scene_assets)
        write("urdf/scene.urdf", xml_bytes(create_scene_urdf(model, project, root, spawn, items, assets, name)))
        world = xml_bytes(create_world(world, items, assets, name))
        write("config/scene_layout.json", json.dumps(create_scene_layout(root, spawn, items, assets),
                                                   indent=2, ensure_ascii=False) + "\n")
        if assets:
            write("config/scene_assets.json", json.dumps(assets, indent=2, ensure_ascii=False) + "\n")
    write("worlds/workbench.sdf", world)
    if controllers:
        write("config/controllers.yaml", json.dumps(controllers, indent=2) + "\n")
    write("config/bridge.yaml", json.dumps(bridges, indent=2) + "\n")
    drive = controllers.get("diff_drive_controller", {}).get("ros__parameters")
    metadata = {
        "step2urdf_version": 1, "robot": robot_name, "spawn_pose": pose, "controllers": spawners,
        "camera": project.camera is not None,
        "diff_drive": None if drive is None else {
            "left_joints": drive["left_wheel_names"], "right_joints": drive["right_wheel_names"],
            "wheel_separation": drive["wheel_separation"], "wheel_radius": drive["wheel_radius"],
        },
    }
    if scene is not None:
        model_origin, model_rpy = xyz_rpy(frame(project.world_origin, project.world_rpy) @ transforms[root.id])
        metadata.update(scene=scene.model_dump(mode="json"), model_pose=[*model_origin, *model_rpy])
    write("config/simulation.json", json.dumps(metadata, indent=2, ensure_ascii=False) + "\n")
    write("config/display.rviz", json.dumps({"Visualization Manager": {
        "Global Options": {"Fixed Frame": fixed_frame},
        "Displays": [{"Class": "rviz_default_plugins/Grid", "Enabled": True, "Name": "Grid"},
                     {"Class": "rviz_default_plugins/RobotModel", "Enabled": True, "Name": "RobotModel",
                      "Description Source": "Topic", "Description Topic": {"Value": "/robot_description",
                                                                           "Durability Policy": "Transient Local"}}],
    }}, indent=2) + "\n")
    for path in ("launch/display.launch.py", "launch/gazebo.launch.py"):
        write(path, (TEMPLATES / path).read_bytes())
    write("README.md", readme(name, controllers, bridges, warnings, has_scene=scene is not None))


def readme(name, controllers, bridges, warnings, *, has_scene):
    lines = [
        f"# {name}", "",
        "目标环境为 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。", "",
        "将本目录放入 ROS 2 工作区的 src/，在工作区根目录执行以下命令。", "",
        "~~~bash", "source /opt/ros/jazzy/setup.bash",
        "rosdep install --from-paths src --ignore-src -r -y",
        "colcon build --symlink-install", "source install/setup.bash", "~~~", "",
        "在 RViz 检查零位、网格和 TF。该启动文件用滑杆发布关节状态。", "",
        "~~~bash", f"ros2 launch {name} display.launch.py", "~~~", "",
        "启动 Gazebo 仿真前关闭上述 RViz 预览。仿真会自行发布关节状态。", "",
        "~~~bash", f"ros2 launch {name} gazebo.launch.py", "~~~", "",
        "可加 gui:=false 启动无窗口仿真。相机需要可用的渲染驱动。", "",
    ]
    if has_scene:
        lines.extend(["场景文件", "",
                      "- urdf/robot.urdf 保存机器人模型。",
                      "- urdf/scene.urdf 保存机器人与环境的组合布局，供 RViz 预览。",
                      "- config/scene_layout.json 记录机器人和环境物件在 world 坐标系中的位置和 RPY。",
                      "- meshes/scene/ 保存导入的 URDF 场景物件的网格。",
                      "- worlds/workbench.sdf 保存 Gazebo 地面与静态障碍物。Gazebo 启动文件在该世界中放置机器人。", ""])
    if "joint_trajectory_controller" in controllers:
        joints = controllers["joint_trajectory_controller"]["ros__parameters"]["joints"]
        joint_names = json.dumps(joints)
        positions = ", ".join("0.0" for _ in joints)
        lines.extend(["位置轨迹 action 为 /joint_trajectory_controller/follow_joint_trajectory。"
                      "以下命令发送回零轨迹。", "", "~~~bash",
                      "ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory \\",
                      "  control_msgs/action/FollowJointTrajectory \\",
                      f"  '{{trajectory: {{joint_names: {joint_names}, points: "
                      f"[{{positions: [{positions}], time_from_start: {{sec: 2}}}}]}}}}'",
                      "~~~", ""])
    if "diff_drive_controller" in controllers:
        lines.extend(["差速控制器使用 /diff_drive_controller/cmd_vel（TwistStamped）。"
                      "以下命令发送约 2 秒低速直行指令，里程计位于 /diff_drive_controller/odom。", "",
                      "~~~bash", "ros2 topic pub --rate 10 --times 20 /diff_drive_controller/cmd_vel \\",
                      "  geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.1}}}'",
                      "~~~", ""])
    if len(bridges) > 1:
        lines.extend(["传感器话题", ""])
        lines.extend(f"- {entry['ros_topic_name']} ({entry['ros_type_name']})" for entry in bridges[1:])
        lines.append("")
    if warnings:
        lines.extend(["导出提示", "", *(f"- {warning}" for warning in warnings), ""])
    return "\n".join(lines)

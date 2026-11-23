from io import BytesIO
import json
import xml.etree.ElementTree as ET
from zipfile import ZipFile

from fastapi.testclient import TestClient
import pytest

from workbench import server
from workbench.demo import demo
from workbench.exporters import export_zip, inspect_export
from workbench.importers import import_model
from workbench.model import Camera, Imu, Mimic
from tests.test_collisions import fixture


def test_fixed_arm_package_has_relocatable_assets_control_and_sensor_roundtrip(tmp_path):
    parts, project = demo("arm")
    project.name = "23 A3"
    project.joints[2].mimic = Mimic(joint=project.joints[1].id, multiplier=-1, offset=0.25)
    project.camera = Camera(parent="wrist", origin=(0.01, 0.02, 0.03), width=640, height=480)
    project.imu = Imu(parent="base_link")
    package = "robot_23_a3_description"
    with ZipFile(BytesIO(export_zip(project, parts, ["ros2"], merge=True))) as archive:
        def read(path):
            return archive.read(f"{package}/{path}")

        robot = ET.fromstring(read("urdf/robot.urdf"))
        mount = robot.find("joint[@name='world_fixed']")
        assert mount.find("parent").get("link") == "world"
        assert mount.find("origin").get("xyz") == "0 0 0"
        package_uri = f"package://{package}/"
        for mesh in robot.findall(".//mesh"):
            uri = mesh.get("filename")
            assert uri.startswith(package_uri)
            assert read(uri.removeprefix(package_uri))
        assert ET.fromstring(read("package.xml")).findtext("name") == package
        assert b"share/${PROJECT_NAME}" in read("CMakeLists.txt")
        simulation = ET.fromstring(read("urdf/simulation.urdf.xacro"))
        control_joint = simulation.find("ros2_control/joint[@name='elbow_pitch']")
        assert control_joint.find("command_interface") is None
        assert float(control_joint.findtext("state_interface[@name='position']/param")) == 0.25
        controller = json.loads(read("config/controllers.yaml"))["joint_trajectory_controller"]["ros__parameters"]
        assert "shoulder_pitch" in controller["joints"] and "elbow_pitch" not in controller["joints"]
        bridge = json.loads(read("config/bridge.yaml"))
        assert {entry["ros_type_name"] for entry in bridge} == {
            "rosgraph_msgs/msg/Clock", "sensor_msgs/msg/Image", "sensor_msgs/msg/CameraInfo", "sensor_msgs/msg/Imu",
        }
        for path in ("launch/display.launch.py", "launch/gazebo.launch.py"):
            compile(read(path), path, "exec")
        archive.extractall(tmp_path)
    _, imported = import_model(tmp_path / package / "urdf/robot.urdf", list(tmp_path.rglob("*.*")))
    assert imported.fixed_base and imported.imu == project.imu
    assert imported.camera.model_dump(exclude={"horizontal_fov"}) == project.camera.model_dump(exclude={"horizontal_fov"})
    assert imported.camera.horizontal_fov == pytest.approx(project.camera.horizontal_fov)
    assert len(imported.links) == len(project.links)


def test_rover_package_uses_wheel_velocity_interfaces_and_spawn_pose(tmp_path):
    parts, project = demo("rover")
    with ZipFile(BytesIO(export_zip(project, parts, ["ros2"]))) as archive:
        package = "scout_4wd_description"
        simulation = ET.fromstring(archive.read(f"{package}/urdf/simulation.urdf.xacro"))
        assert len(simulation.findall("ros2_control/joint/command_interface[@name='velocity']")) == 4
        configuration = json.loads(archive.read(f"{package}/config/controllers.yaml"))
        assert "joint_trajectory_controller" not in configuration
        drive = configuration["diff_drive_controller"]["ros__parameters"]
        assert drive["left_wheel_names"] == ["front_left_axle", "rear_left_axle"]
        assert drive["right_wheel_names"] == ["front_right_axle", "rear_right_axle"]
        assert drive["wheel_separation"] == pytest.approx(0.39)
        assert drive["wheel_radius"] == pytest.approx(0.088)
        launch = json.loads(archive.read(f"{package}/config/simulation.json"))
        assert launch["spawn_pose"] == [0, 0, 0.13, 0, 0, 0]
        assert "diff_drive_controller" in launch["controllers"]
        archive.extractall(tmp_path)
    _, imported = import_model(tmp_path / package / "urdf/robot.urdf", list(tmp_path.rglob("*.*")))
    assert not imported.fixed_base and imported.diff_drive == project.diff_drive
    assert imported.world_origin == pytest.approx((0, 0, 0.13))


def test_ros2_check_rejects_default_zero_missing_collision_and_computed_inertia():
    parts, project = fixture()
    joint = project.joints[0]
    original_lower = joint.lower
    joint.lower = 0.1
    errors, _ = inspect_export(project, parts, ["ros2"], False)
    assert any("零位" in error for error in errors)
    joint.lower = original_lower
    moving = next(link for link in project.links if link.id == joint.child)
    moving.collision = "none"
    errors, _ = inspect_export(project, parts, ["ros2"], False)
    assert any("缺少碰撞体" in error for error in errors)
    moving.collision = "box"
    parts[moving.parts[0]]["inertia_per_kg"] = (-1, -1, -1, 0, 0, 0)
    errors, _ = inspect_export(project, parts, ["ros2"], False)
    assert any("惯量无效" in error for error in errors)


def test_validate_and_download_reuse_the_same_ros2_package(tmp_path, monkeypatch):
    monkeypatch.setattr(server, "CACHE", tmp_path)
    parts, project = demo("rover")
    job = server.create_job(parts, project, "test")["id"]
    calls = []
    original = server.export_zip

    def count(*args, **kwargs):
        calls.append(1)
        return original(*args, **kwargs)

    monkeypatch.setattr(server, "export_zip", count)
    with TestClient(server.app) as client:
        path = f"/api/projects/{job}"
        request = {"project": project.model_dump(), "formats": ["ros2"]}
        check = client.post(path + "/validate", json=request)
        assert check.status_code == 200 and not check.json()["errors"]
        result = client.post(path + "/export", json=request)
        assert result.status_code == 200
        assert "-ros2-jazzy.zip" in result.headers["Content-Disposition"]
        assert len(calls) == 1
        request["merge"] = True
        assert client.post(path + "/export", json=request).status_code == 200
        assert len(calls) == 2

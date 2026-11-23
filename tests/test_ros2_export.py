from io import BytesIO
import json
import xml.etree.ElementTree as ET
from zipfile import ZipFile

from fastapi.testclient import TestClient
import pytest
import trimesh

from workbench import server
from workbench.demo import demo
from workbench.exporters import export_zip, inspect_export
from workbench.importers import import_model
from workbench.model import Camera, Imu, Mimic, SceneObject, ScenePose, SimulationScene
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


@pytest.mark.parametrize(("demo_name", "ground"), [("arm", False), ("rover", True)])
def test_scene_exports_matching_world_and_rviz_layout_and_roundtrips(tmp_path, demo_name, ground):
    parts, project = demo(demo_name)
    model_spawn = project.links[0].origin
    project.scene = SimulationScene(
        ground=ground, ground_size=(8, 6), spawn=ScenePose(origin=(1.5, -0.6, 0.4), rpy=(0, 0, 0.8)),
        objects=[
            SceneObject(id="wall", name="wall", shape="box", size=(0.2, 2, 1), color="#5c7689",
                        origin=(2, 0, 0.5), rpy=(0, 0, 0.4)),
            SceneObject(id="column", name="wall", shape="cylinder", size=(0.2, 0.5), color="#458fa0"),
            SceneObject(id="ball", name="ball", shape="sphere", size=(0.15,), color="#b67196"),
        ],
    )
    package = project.name.lower() + "_description"
    with ZipFile(BytesIO(export_zip(project, parts, ["ros2"]))) as archive:
        def read(path):
            return archive.read(f"{package}/{path}")

        world = ET.fromstring(read("worlds/workbench.sdf")).find("world")
        assert world.get("name") == "step2urdf"
        assert (world.find("model[@name='ground']") is not None) == ground
        if ground:
            assert world.findtext("model[@name='ground']/pose") == "0 0 -0.05 0 0 0"
            assert world.findtext("model[@name='ground']/link/collision/geometry/box/size") == "8 6 0.1"
        wall = world.find("model[@name='scene_wall']")
        assert wall.findtext("static") == "true"
        assert wall.findtext("pose") == "2 0 0.5 0 0 0.4"
        assert wall.findtext("link/collision/geometry/box/size") == "0.2 2 1"
        assert world.findtext("model[@name='scene_wall_2']/link/collision/geometry/cylinder/radius") == "0.2"
        assert world.findtext("model[@name='scene_ball']/link/collision/geometry/sphere/radius") == "0.15"

        robot = ET.fromstring(read("urdf/robot.urdf"))
        layout = ET.fromstring(read("urdf/scene.urdf"))
        assert robot.find("link[@name='scene_wall']") is None
        assert layout.find("link[@name='scene_wall']/collision/geometry/box").get("size") == "0.2 2 1"
        assert layout.find("joint[@name='scene_wall_mount']/origin").get("rpy") == "0 0 0.4"
        assert layout.find("joint[@name='scene_wall_mount']/parent").get("link") == "world"
        mount = "world_fixed" if project.fixed_base else "scene_robot_mount"
        assert layout.find(f"joint[@name='{mount}']/origin").get("xyz") == "1.5 -0.6 0.4"
        metadata = json.loads(read("config/simulation.json"))
        if project.fixed_base:
            assert robot.find("joint[@name='world_fixed']/origin").get("xyz") == "1.5 -0.6 0.4"
            assert metadata["spawn_pose"] == [0] * 6
        else:
            assert robot.find("link[@name='world']") is None
            assert metadata["spawn_pose"] == pytest.approx([1.5, -0.6, 0.4, 0, 0, 0.8])
        archive.extractall(tmp_path)
    _, imported = import_model(tmp_path / package / "urdf/robot.urdf", list(tmp_path.rglob("*.*")))
    assert imported.scene == project.scene
    assert imported.world_origin == pytest.approx(model_spawn)
    assert imported.fixed_base == project.fixed_base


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


def test_import_urdf_scenery_preserves_resources_roles_and_world_pose(tmp_path, monkeypatch):
    monkeypatch.setattr(server, "CACHE", tmp_path)
    contents = BytesIO()
    with ZipFile(contents, "w") as archive:
        archive.writestr("fixture/urdf/workcell.urdf", """<robot name="workcell">
          <link name="world"/>
          <link name="fixture">
            <collision><geometry><box size="1 1 0.2"/></geometry></collision>
          </link>
          <link name="tool">
            <visual>
              <origin xyz="0.1 0 0"/>
              <geometry><mesh filename="package://fixture/meshes/tool.stl" scale="2 1 1"/></geometry>
              <material name="grey"><color rgba="0.4 0.5 0.6 1"/></material>
            </visual>
          </link>
          <joint name="mount" type="fixed">
            <parent link="world"/><child link="fixture"/><origin xyz="1 2 0.2"/>
          </joint>
          <joint name="tool_mount" type="fixed">
            <parent link="fixture"/><child link="tool"/><origin xyz="0.6 0 0"/>
          </joint>
        </robot>""")
        archive.writestr("fixture/meshes/tool.stl", trimesh.creation.box(extents=(0.2, 0.4, 0.6)).export(file_type="stl"))

    with TestClient(server.app) as client:
        created = client.post("/api/demo/rover").json()
        url = f"/api/projects/{created['id']}"
        upload = client.post(url + "/scene-assets", files={"files": ("fixture.zip", contents.getvalue())})
        assert upload.status_code == 200, upload.text
        payload = upload.json()
        item, asset = payload["item"], payload["asset"]
        assert item["origin"] == [1, 2, 0.2]
        assert item["shape"] == "urdf"
        visual = next(part for part in asset["parts"] if part["visual"])
        assert [minimum[0] for minimum in visual["bounds"]] == pytest.approx([0.5, 0.9])
        item["origin"], item["rpy"] = [1.25, -0.8, 0.1], [0, 0, 1.2]
        project = created["project"]
        project["scene"] = {"ground": False, "objects": [
            item, {"id": "barrier", "name": "barrier", "shape": "box", "size": [0.1, 2, 0.5], "color": "#538899"},
        ]}
        assert client.put(url, json=project).status_code == 200
        saved = client.get(url).json()
        assert saved["parts"] == created["parts"]
        assert item["asset"] in saved["scene_assets"]
        data = {"project": project, "formats": ["ros2"]}
        assert not client.post(url + "/validate", json=data).json()["errors"]
        exported = client.post(url + "/export", json=data)
        assert exported.status_code == 200
        with ZipFile(BytesIO(exported.content)) as archive:
            package = "scout_4wd_description"
            layout = ET.fromstring(archive.read(f"{package}/urdf/scene.urdf"))
            mount = layout.find("joint[@name='scene_workcell_mount']/origin")
            assert mount.attrib == {"xyz": "1.25 -0.8 0.1", "rpy": "0 0 1.2"}
            node = layout.find("link[@name='scene_workcell']")
            for role in ("visual", "collision"):
                filename = node.find(f"{role}/geometry/mesh").get("filename")
                assert filename.startswith(f"package://{package}/meshes/scene/")
                assert archive.getinfo(filename.removeprefix("package://")).file_size > 84
            world = ET.fromstring(archive.read(f"{package}/worlds/workbench.sdf")).find("world")
            assert world.findtext("model[@name='scene_workcell']/pose") == "1.25 -0.8 0.1 0 0 1.2"
            assert world.findtext("model[@name='scene_workcell']/static") == "true"
            assert world.findtext("model[@name='scene_workcell']/link/visual/geometry/mesh/uri").startswith(f"model://{package}/")
            layout_json = json.loads(archive.read(f"{package}/config/scene_layout.json"))
            assert layout_json["frame_id"] == "world"
            assert layout_json["objects"][0]["xyz"] == item["origin"]
            assert layout_json["objects"][0]["source"] == "workcell.urdf"
            assert layout_json["objects"][1]["shape"] == "box"

        restored = client.post("/api/import", files={"files": ("workcell-scene.zip", exported.content)})
        assert restored.status_code == 200, restored.text
        assert restored.json()["project"]["scene"]["objects"][0] == item
        assert item["asset"] in restored.json()["scene_assets"]
        backup = client.post("/api/import", files={"files": ("scout.cad2urdf.json", json.dumps(saved))})
        assert backup.status_code == 200, backup.text
        assert backup.json()["scene_assets"] == saved["scene_assets"]

"""Serialize the editable static environment into Gazebo and RViz assets."""
from __future__ import annotations

from copy import deepcopy
import xml.etree.ElementTree as ET

from .model import SceneObject, frame, identifier, numbers, xyz_rpy


def scene_spawn_transform(project, root_transform):
    spawn = project.scene.spawn if project.scene is not None else None
    if spawn is not None:
        return frame(spawn.origin, spawn.rpy)
    return frame(project.world_origin, project.world_rpy) @ root_transform


def unique_name(name, used):
    base = name
    index = 1
    while name in used:
        index += 1
        name = f"{base}_{index}"
    used.add(name)
    return name


def scene_objects(scene, reserved=()):
    used = set(reserved)
    if scene.ground:
        thickness = 0.1
        ground = SceneObject(id="ground", name="ground", shape="box", size=(*scene.ground_size, thickness),
                             origin=(0, 0, -thickness / 2), color="#596571")
        yield unique_name("ground", used), ground
    for item in scene.objects:
        yield unique_name("scene_" + identifier(item.name, "object"), used), item


def rgba(color):
    return numbers([*(int(color[i:i + 2], 16) / 255 for i in (1, 3, 5)), 1])


def add_shape(node, shape, attributes, *, sdf):
    geometry = ET.SubElement(node, "geometry")
    if sdf:
        element = ET.SubElement(geometry, shape)
        for key, value in attributes.items():
            ET.SubElement(element, key).text = value
    else:
        ET.SubElement(geometry, shape, attributes)


def scene_geometry(item, assets, package, *, sdf):
    if item.shape == "urdf":
        scheme, key = ("model", "uri") if sdf else ("package", "filename")
        for part in assets[item.asset]["parts"]:
            yield "mesh", {key: f"{scheme}://{package}/{part['path']}"}, part
    else:
        if item.shape == "box":
            dimensions = {"size": numbers(item.size)}
        else:
            labels = ("radius", "length") if item.shape == "cylinder" else ("radius",)
            dimensions = {key: numbers([value]) for key, value in zip(labels, item.size)}
        yield item.shape, dimensions, {"visual": True, "collision": True, "color": item.color}


def add_scene_geometry(body, name, item, assets, package, *, sdf):
    for index, (shape, attributes, part) in enumerate(scene_geometry(item, assets, package, sdf=sdf)):
        for role in ("collision", "visual"):
            if not part[role]:
                continue
            label = f"{role}_{index}"
            node = ET.SubElement(body, role, name=label)
            add_shape(node, shape, attributes, sdf=sdf)
            if role == "visual":
                color = rgba(part["color"])
                if sdf:
                    material = ET.SubElement(node, "material")
                    for channel in ("ambient", "diffuse"):
                        ET.SubElement(material, channel).text = color
                else:
                    material = ET.SubElement(node, "material", name=f"{name}_{label}_material")
                    ET.SubElement(material, "color", rgba=color)


def create_world(template, items, assets, package):
    root = ET.fromstring(template)
    world = root.find("world")
    world.remove(world.find("model[@name='ground']"))
    for name, item in items:
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = numbers((*item.origin, *item.rpy))
        link = ET.SubElement(model, "link", name="body")
        add_scene_geometry(link, name, item, assets, package, sdf=True)
    return root


def fixed_joint(model, name, parent, child, origin, rpy):
    joint = ET.SubElement(model, "joint", name=name, type="fixed")
    ET.SubElement(joint, "parent", link=parent)
    ET.SubElement(joint, "child", link=child)
    ET.SubElement(joint, "origin", xyz=numbers(origin), rpy=numbers(rpy))


def create_scene_urdf(robot, project, root_link, spawn_transform, items, assets, package):
    """Attach the free robot and the static scenery to a common RViz frame."""
    model = deepcopy(robot)
    model.set("name", f"{robot.get('name')}_scene")
    for extension in model.findall("gazebo"):
        model.remove(extension)
    joints = {joint.get("name") for joint in model.findall("joint")}
    root_name = identifier(root_link.name)
    if not project.fixed_base:
        ET.SubElement(model, "link", name="world")
        fixed_joint(model, unique_name("scene_robot_mount", joints), "world", root_name,
                    *xyz_rpy(spawn_transform))
    for name, item in items:
        body = ET.SubElement(model, "link", name=name)
        add_scene_geometry(body, name, item, assets, package, sdf=False)
        fixed_joint(model, unique_name(f"{name}_mount", joints), "world", name, item.origin, item.rpy)
    return model


def create_scene_layout(root_link, spawn_transform, items, assets):
    origin, rpy = xyz_rpy(spawn_transform)
    objects = []
    for frame_id, item in items:
        entry = {"name": item.name, "frame_id": frame_id, "shape": item.shape, "xyz": item.origin, "rpy": item.rpy}
        if item.shape == "urdf":
            entry.update(source=assets[item.asset]["source"], meshes=[part["path"] for part in assets[item.asset]["parts"]])
        else:
            entry["size"] = item.size
        objects.append(entry)
    return {"frame_id": "world", "vertical_axis": "Z", "length_unit": "m", "angle_unit": "rad",
            "robot": {"root_link": identifier(root_link.name), "urdf": "urdf/robot.urdf", "xyz": origin, "rpy": rpy},
            "objects": objects}

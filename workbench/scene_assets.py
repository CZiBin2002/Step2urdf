"""Import fixed URDF scenery and keep its geometry portable across exports."""
from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from uuid import uuid4

import trimesh

from .importers import geometry, import_urdf
from .model import SceneUrdf
from .step import mesh_part


def import_scene_asset(file, files):
    parts, source = import_urdf(file, files, geometry_only=True)
    if not parts:
        raise ValueError("URDF 没有可导入的视觉或碰撞几何。")
    key = uuid4().hex
    scene_item = SceneUrdf(id=key, name=source.name, asset=key, origin=source.world_origin, rpy=source.world_rpy)
    return scene_item, {"source": file.name, "parts": list(parts.values())}


def write_scene_assets(archive, package, scene, assets):
    paths = {}
    for item in scene.objects:
        if item.shape != "urdf" or item.asset in paths:
            continue
        asset = assets.get(item.asset)
        if asset is None:
            raise ValueError(f"场景物件 {item.name} 的 URDF 网格资源缺失。")
        exported = []
        for index, part in enumerate(asset["parts"]):
            path = f"meshes/scene/{item.asset}/{index}.stl"
            mesh = trimesh.Trimesh(vertices=part["vertices"], faces=part["faces"], process=False)
            archive.writestr(f"{package}/{path}", trimesh.exchange.stl.export_stl(mesh))
            entry = {key: part[key] for key in ("name", "color", "visual", "collision")}
            exported.append(dict(entry, path=path))
        paths[item.asset] = {"source": asset["source"], "parts": exported}
    return paths


def restore_scene_assets(file, files, scene):
    referenced = {item.asset for item in scene.objects if item.shape == "urdf"} if scene is not None else set()
    if not referenced:
        return {}
    manifest = file.parent.parent / "config" / "scene_assets.json"
    if file.name != "robot.urdf" or manifest not in files:
        raise ValueError("场景缺少 URDF 资源清单，请导入完整的 ROS 2 包。")
    data = json.loads(manifest.read_text(encoding="utf-8"))
    restored = {}
    for key in referenced:
        asset = data[key]
        parts = []
        for entry in asset["parts"]:
            # Exported paths are relative to the package root.
            element = ET.Element("mesh", filename=f"../{entry['path']}")
            mesh = geometry(element, file, files)
            parts.append(mesh_part(entry["name"], [asset["source"]], mesh.vertices, mesh.faces,
                                   color=entry["color"], visual=entry["visual"], collision=entry["collision"]))
        if not parts:
            raise ValueError(f"场景资源 {asset['source']} 没有可用网格。")
        restored[key] = {"source": asset["source"], "parts": parts}
    return restored

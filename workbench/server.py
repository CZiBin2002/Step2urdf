from __future__ import annotations

import json
import os
import re
import tempfile
from collections import OrderedDict
from threading import RLock
from io import BytesIO
from pathlib import Path, PurePosixPath
from typing import Literal
from uuid import uuid4
from zipfile import BadZipFile, ZipFile

import numpy as np
from fastapi import FastAPI, File, Form, HTTPException, UploadFile
from fastapi.responses import Response
from fastapi.staticfiles import StaticFiles
from pydantic import Field, ValidationError

from .demo import demo
from .collision_geometry import collision_meshes
from .collisions import CollisionScene
from .exporters import export_zip, inspect_export
from .importers import MODEL_TYPES, import_model
from .model import Model, Project, frame, identifier, properties, tensor_values
from .scene_assets import import_scene_asset, restore_scene_assets
from .suggestions import axis_suggestions, propose_links, structure

ROOT = Path(__file__).resolve().parent.parent
CACHE = Path(os.environ.get("STEP2URDF_PROJECTS", ROOT / ".projects"))
UPLOAD_LIMIT = 200 * 1024 * 1024
FILE_LIMIT = 4096
app = FastAPI(title="Step2URDF API")
_scenes = OrderedDict()
_scenes_lock = RLock()
_prepared_ros2 = None
_prepared_ros2_lock = RLock()
_project_writes_lock = RLock()


class ExportRequest(Model):
    project: Project
    formats: list[Literal["urdf", "ros2", "mjcf", "usd"]]
    merge: bool = False
    simplify_urdf: bool = False
    training: Literal["isaac", "mjlab"] | None = None


class AxisRequest(Model):
    project: Project
    parent: str
    child: str


class MotionRequest(Model):
    project: Project
    start: dict[str, float] = Field(default_factory=dict)
    target: dict[str, float] = Field(default_factory=dict)


class LimitsRequest(Model):
    project: Project
    pose: dict[str, float] = Field(default_factory=dict)
    joint: str
    linear_span: float = Field(default=0.5, gt=0, le=5)


def collision_scene(job, project):
    # Motion coordinates and bounds do not change collision geometry or CAD frames.
    topology = project.model_dump(exclude={"zero_pose", "world_origin", "world_rpy", "camera", "imu", "diff_drive", "scene"})
    for joint in topology["joints"]:
        for key in ("lower", "upper", "effort", "velocity", "damping", "friction"):
            joint.pop(key)
    key = (job, json.dumps(topology, sort_keys=True))
    with _scenes_lock:
        if key not in _scenes:
            _scenes[key] = CollisionScene(project, read_job(job)["parts"])
            while len(_scenes) > 3:
                _scenes.popitem(last=False)
        _scenes.move_to_end(key)
        return _scenes[key]


def job_path(job: str):
    if not re.fullmatch("[a-f0-9]{32}", job):
        raise HTTPException(404, "项目不存在。")
    path = CACHE / f"{job}.json"
    if not path.is_file():
        raise HTTPException(404, "项目不存在。")
    return path


def read_job(job: str):
    return json.loads(job_path(job).read_text(encoding="utf-8"))


def ros2_export(job, request):
    global _prepared_ros2
    stat = job_path(job).stat()
    key = (job, stat.st_mtime_ns, stat.st_size, request.model_dump_json())
    with _prepared_ros2_lock:
        if _prepared_ros2 is not None and _prepared_ros2[0] == key:
            return _prepared_ros2[1]
        payload = read_job(job)
        bundle = export_zip(request.project, payload["parts"], request.formats, request.merge,
                            simplify_urdf=request.simplify_urdf, scene_assets=payload.get("scene_assets"))
        # A validation followed by a download can reuse one bounded in-memory package.
        _prepared_ros2 = (key, bundle) if len(bundle) <= 64 * 1024 * 1024 else None
        return bundle


def persist(job: str, payload: dict):
    CACHE.mkdir(parents=True, exist_ok=True)
    target = CACHE / f"{job}.json"
    path = None
    try:
        with tempfile.NamedTemporaryFile("w", dir=CACHE, delete=False, encoding="utf-8") as staging:
            path = Path(staging.name)
            json.dump(payload, staging, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        path.replace(target)
    finally:
        if path is not None:
            path.unlink(missing_ok=True)


def create_job(parts, project, source, scene_assets=None):
    job = uuid4().hex
    payload = {"version": 1, "id": job, "source": source, "parts": parts, "project": project.model_dump()}
    if scene_assets:
        payload["scene_assets"] = scene_assets
    persist(job, payload)
    return payload


def safe_name(name):
    raw = name.replace("\\", "/")
    path = PurePosixPath(raw)
    if not path.parts or path.is_absolute() or any(
        component in {"..", "."} or ":" in component or component.rstrip(" .") != component
        for component in path.parts
    ):
        raise ValueError("资源包包含无效的文件路径。")
    return path


def read_assets(files, root):
    written = {}
    uploaded_bytes = 0
    asset_bytes = 0

    def save(name, data):
        relative = safe_name(name)
        if len(written) >= FILE_LIMIT or relative.as_posix().casefold() in written:
            raise ValueError("资源包文件过多或文件路径重复。")
        target = root.joinpath(*relative.parts)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        written[relative.as_posix().casefold()] = target

    for file in files:
        raw = file.file.read(UPLOAD_LIMIT - uploaded_bytes + 1)
        uploaded_bytes += len(raw)
        if uploaded_bytes > UPLOAD_LIMIT:
            raise ValueError("文件总大小超过 200 MB。")
        name = file.filename or "model"
        if Path(name).suffix.lower() != ".zip":
            asset_bytes += len(raw)
            if asset_bytes > UPLOAD_LIMIT:
                raise ValueError("模型与解压后的资源总大小超过 200 MB。")
            save(name, raw)
            continue
        with ZipFile(BytesIO(raw)) as archive:
            entries = [entry for entry in archive.infolist() if not entry.is_dir()]
            if (len(entries) + len(written) > FILE_LIMIT
                    or asset_bytes + sum(entry.file_size for entry in entries) > UPLOAD_LIMIT):
                raise ValueError("ZIP 解压后超过文件数或大小限制。")
            for entry in entries:
                if entry.filename.startswith("__MACOSX/"):
                    continue
                save(entry.filename, archive.read(entry))
                asset_bytes += entry.file_size
    return list(written.values())


def check_saved_mesh(part):
    if not isinstance(part["name"], str) or not re.fullmatch(r"#[0-9a-fA-F]{6}", part["color"]):
        raise ValueError("工程内的零件格式无效。")
    vertices, faces = np.asarray(part["vertices"]), np.asarray(part["faces"])
    if (vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all() or
            faces.ndim != 2 or faces.shape[1] != 3 or not np.issubdtype(faces.dtype, np.integer) or
            not len(faces) or faces.min() < 0 or faces.max() >= len(vertices)):
        raise ValueError("工程包含无效网格。")


def restore(path):
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("version") != 1 or not isinstance(payload.get("parts"), dict):
        raise ValueError("无法读取工程。请选择 Step2URDF 保存的工程文件。")
    parts = payload["parts"]
    for key, part in parts.items():
        if part["id"] != key:
            raise ValueError("工程内的零件格式无效。")
        check_saved_mesh(part)
    scene_assets = payload.get("scene_assets", {})
    if not isinstance(scene_assets, dict):
        raise ValueError("工程内的场景 URDF 资源格式无效。")
    for asset in scene_assets.values():
        if not isinstance(asset["source"], str) or not asset["parts"]:
            raise ValueError("工程内的场景 URDF 资源格式无效。")
        for part in asset["parts"]:
            check_saved_mesh(part)
            if not all(isinstance(part[role], bool) for role in ("visual", "collision")):
                raise ValueError("工程内的场景 URDF 资源格式无效。")
    project = Project.model_validate(payload["project"])
    if project.scene and any(item.shape == "urdf" and item.asset not in scene_assets for item in project.scene.objects):
        raise ValueError("工程缺少场景 URDF 网格资源。")
    return parts, project, scene_assets


@app.get("/api/projects")
def projects():
    if not CACHE.exists():
        return []
    found = []
    for path in sorted(CACHE.glob("*.json"), key=lambda file: file.stat().st_mtime, reverse=True)[:30]:
        data = read_job(path.stem)
        found.append({"id": data["id"], "name": data["project"]["name"], "source": data["source"]})
    return found


@app.get("/api/projects/{job}")
def get_project(job: str):
    return Response(job_path(job).read_bytes(), media_type="application/json")


@app.post("/api/demo/{sample}")
def new_demo(sample: Literal["arm", "rover"]):
    parts, project = demo(sample)
    return create_job(parts, project, "内置示例")


@app.post("/api/import")
def upload(files: list[UploadFile] = File(...), preferred: str = Form("")):
    try:
        with tempfile.TemporaryDirectory(prefix="step2urdf-") as directory:
            root = Path(directory)
            assets = read_assets(files, root)
            project_file = next((file for file in assets if file.name.endswith(".cad2urdf.json")), None)
            if project_file:
                parts, project, scene_assets = restore(project_file)
                return create_job(parts, project, project_file.name, scene_assets)
            candidates = [file for file in assets if file.suffix.lower() in MODEL_TYPES]
            selected = next((file for file in candidates if file.relative_to(root).as_posix() == preferred), None)
            if selected is None:
                priority = {".urdf": 0, ".step": 1, ".stp": 1, ".mjcf": 2, ".xml": 2,
                            ".usd": 3, ".usda": 3, ".usdc": 3}
                selected = min(candidates, key=lambda file: (priority[file.suffix.lower()], len(file.parts), file.name),
                               default=None)
            if selected is None:
                raise ValueError("未找到 STEP、URDF、MJCF、USD 或 Step2URDF 工程文件。")
            parts, project = import_model(selected, assets)
            return create_job(parts, project, selected.name, restore_scene_assets(selected, assets, project.scene))
    except (ValueError, RuntimeError, BadZipFile, KeyError, IndexError, TypeError, OSError, SyntaxError, ValidationError) as error:
        raise HTTPException(422, str(error)) from error


@app.put("/api/projects/{job}")
def save_project(job: str, project: Project):
    with _project_writes_lock:
        payload = read_job(job)
        payload["project"] = project.model_dump()
        persist(job, payload)
    return {"saved": True}


@app.post("/api/projects/{job}/scene-assets")
def upload_scene_asset(job: str, files: list[UploadFile] = File(...), preferred: str = Form("")):
    job_path(job)
    try:
        with tempfile.TemporaryDirectory(prefix="step2urdf-scene-") as directory:
            root = Path(directory)
            files = read_assets(files, root)
            candidates = [file for file in files if file.suffix.lower() == ".urdf"]
            source = next((file for file in candidates if file.relative_to(root).as_posix() == preferred), None)
            if source is None:
                source = min(candidates, key=lambda file: (len(file.parts), file.name), default=None)
            if source is None:
                raise ValueError("未找到 URDF。请选择 URDF 文件、资源文件夹或 ZIP。")
            item, asset = import_scene_asset(source, files)
        with _project_writes_lock:
            payload = read_job(job)
            payload.setdefault("scene_assets", {})[item.asset] = asset
            persist(job, payload)
        return Response(json.dumps({"item": item.model_dump(), "asset": asset}, ensure_ascii=False),
                        media_type="application/json")
    except (ValueError, RuntimeError, BadZipFile, KeyError, IndexError, TypeError, OSError, SyntaxError, ValidationError) as error:
        raise HTTPException(422, str(error)) from error


@app.post("/api/projects/{job}/validate")
def validate_project(job: str, request: ExportRequest):
    if request.formats == ["ros2"] and request.training is None:
        try:
            with ZipFile(BytesIO(ros2_export(job, request))) as archive:
                return {"errors": [], "warnings": json.loads(archive.read("validation.json"))["warnings"]}
        except (ValueError, RuntimeError, KeyError) as error:
            return {"errors": [str(error)], "warnings": []}
    payload = read_job(job)
    errors, warnings = inspect_export(request.project, payload["parts"], request.formats, request.merge,
                                      simplify_urdf=request.simplify_urdf, scene_assets=payload.get("scene_assets"))
    return {"errors": errors, "warnings": warnings}


@app.post("/api/projects/{job}/properties")
def mass_properties(job: str, project: Project):
    parts = read_job(job)["parts"]
    result = {}
    joints = {joint.child: joint for joint in project.joints}
    for link in project.links:
        if any(key not in parts for key in link.parts):
            continue
        pose = frame(joints[link.id].anchor if link.id in joints else link.origin, link.rpy)
        mass, center, inertia = properties(link, parts, pose)
        result[link.id] = {"mass": mass, "center": center.tolist(), "inertia": tensor_values(inertia)}
    return result


@app.post("/api/projects/{job}/structure")
def get_structure(job: str, project: Project):
    return structure(project, read_job(job)["parts"])


@app.post("/api/projects/{job}/suggestions")
def suggest(job: str, project: Project):
    return propose_links(structure(project, read_job(job)["parts"]))


@app.post("/api/projects/{job}/axes")
def axes(job: str, request: AxisRequest):
    try:
        return axis_suggestions(structure(request.project, read_job(job)["parts"]), request.parent, request.child)
    except (ValueError, KeyError) as error:
        raise HTTPException(422, str(error)) from error


@app.post("/api/projects/{job}/collision-geometry")
def collision_geometry(job: str, project: Project):
    try:
        parts = read_job(job)["parts"]
        incoming = {joint.child: joint for joint in project.joints}
        result = {}
        for link in project.links:
            transform = frame(incoming[link.id].anchor if link.id in incoming else link.origin, link.rpy)
            meshes = collision_meshes(link, parts, transform)
            result[link.id] = [{"vertices": mesh.vertices.tolist(), "faces": mesh.faces.tolist()} for mesh in meshes]
        return result
    except (ValueError, RuntimeError, KeyError) as error:
        raise HTTPException(422, str(error)) from error


@app.post("/api/projects/{job}/motion")
def check_motion(job: str, request: MotionRequest):
    try:
        scene = collision_scene(job, request.project)
        with scene.lock:
            return scene.sweep(request.project, request.start, request.target)
    except (ValueError, RuntimeError, KeyError) as error:
        raise HTTPException(422, str(error)) from error


@app.post("/api/projects/{job}/collision-limits")
def collision_limits(job: str, request: LimitsRequest):
    try:
        scene = collision_scene(job, request.project)
        with scene.lock:
            return scene.limits(request.project, request.pose, request.joint, request.linear_span)
    except (ValueError, RuntimeError, KeyError) as error:
        raise HTTPException(422, str(error)) from error


@app.post("/api/projects/{job}/export")
def export(job: str, request: ExportRequest):
    try:
        if not request.formats and not request.training:
            raise ValueError("请选择导出格式。")
        if request.formats == ["ros2"] and request.training is None:
            result = ros2_export(job, request)
        else:
            payload = read_job(job)
            result = export_zip(request.project, payload["parts"], request.formats, request.merge,
                                request.training, simplify_urdf=request.simplify_urdf, scene_assets=payload.get("scene_assets"))
    except (ValueError, RuntimeError, KeyError) as error:
        raise HTTPException(422, str(error)) from error
    name = identifier(request.project.name)
    suffix = f"-{request.training}-training" if request.training else ""
    if "ros2" in request.formats:
        suffix += "-ros2-jazzy"
    if request.simplify_urdf and {"ros2", "urdf"}.intersection(request.formats):
        suffix += "-simplified"
    return Response(result, media_type="application/zip",
                    headers={"Content-Disposition": f'attachment; filename="{name}{suffix}.zip"'})


if (ROOT / "dist").is_dir():
    app.mount("/", StaticFiles(directory=ROOT / "dist", html=True), name="workbench")

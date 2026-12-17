"""Keep the lossless v1 snapshot immutable. Only the project overlay is edited."""
import json
import re
import tempfile
from contextlib import contextmanager
from pathlib import Path
from threading import Lock

import numpy as np
import orjson
from fastapi import HTTPException


@contextmanager
def atomic_file(target):
    target.parent.mkdir(parents=True, exist_ok=True)
    stream = tempfile.NamedTemporaryFile(dir=target.parent, delete=False)
    staging = Path(stream.name)
    try:
        with stream:
            yield stream
        staging.replace(target)
    finally:
        staging.unlink(missing_ok=True)


def write_json(path, data):
    with atomic_file(path) as stream:
        stream.write(json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode())


def snapshot(root, job):
    if not re.fullmatch("[a-f0-9]{32}", job):
        raise HTTPException(404, "项目不存在。")
    path = root / f"{job}.json"
    if not path.is_file():
        raise HTTPException(404, "项目不存在。")
    return path


def edited(path):
    return path.with_suffix(".edit")


def modified(path):
    overlay = edited(path)
    return overlay.stat().st_mtime_ns if overlay.exists() else path.stat().st_mtime_ns


def describe(data):
    # Explicit offsets also work for all-numeric part IDs reordered by JavaScript.
    parts, layout, offset = {}, {}, 0
    for key, part in data["parts"].items():
        parts[key] = {k: v for k, v in part.items() if k not in ("vertices", "faces")}
        vertices, faces = len(part["vertices"]), len(part["faces"])
        layout[key] = [offset, vertices, faces]
        offset += (vertices + faces) * 12
    return {**data, "parts": parts, "meshLayout": layout, "meshBytes": offset}


def write_mesh(path, data):
    # Each part contains XYZ float32 positions followed by uint32 triangle indices.
    with atomic_file(path.with_suffix(".mesh")) as stream:
        for part in data["parts"].values():
            stream.write(np.asarray(part["vertices"], dtype="<f4").tobytes())
            stream.write(np.asarray(part["faces"], dtype="<u4").tobytes())


def summary(path):
    # Listing projects needs neither the cylinder features nor the mesh layout.
    index = path.with_suffix(".index")
    if not index.exists():
        data = read(path, compact=True)
        write_json(index, {"id": data["id"], "source": data["source"], "name": data["project"]["name"]})
    item = json.loads(index.read_bytes())
    overlay = edited(path)
    if overlay.exists():
        item["name"] = json.loads(overlay.read_bytes())["name"]
    return item


def create(path, data):
    metadata = describe(data)
    if any(isinstance(part["vertices"], np.ndarray) for part in data["parts"].values()):
        # Vertices are finite float64, validated by mesh_part. Check remaining
        # fields before using the NumPy encoder, which would turn NaN into null.
        json.dumps(metadata, allow_nan=False)
        with atomic_file(path) as stream:
            stream.write(orjson.dumps(data, option=orjson.OPT_SERIALIZE_NUMPY))
    else:
        write_json(path, data)
    write_json(path.with_suffix(".meta"), metadata)


# Serialize cold conversions so concurrent clients don't parse the same large file twice.
conversion = Lock()


def read(path, *, compact=False, mesh=False, preview=False):
    meta = path.with_suffix(".meta")
    binary = path.with_suffix(".mesh")
    if compact:
        with conversion:
            data = json.loads(meta.read_bytes()) if meta.exists() else None
            if data is None or (mesh and (not binary.exists() or binary.stat().st_size != data["meshBytes"])):
                original = json.loads(path.read_bytes())
                if data is None:
                    data = describe(original)
                    write_json(meta, data)
                if mesh or preview:
                    write_mesh(path, original)
    else:
        data = json.loads(path.read_bytes())
    overlay = edited(path)
    if overlay.exists():
        data["project"] = json.loads(overlay.read_bytes())
    return data

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from workbench import server, storage


class StorageTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        cache = patch.object(server, "CACHE", self.root)
        cache.start()
        self.addCleanup(cache.stop)
        parts, project = server.demo("arm")
        self.original = server.create_job(parts, project, "测试.step")
        self.job = self.original["id"]
        self.path = storage.snapshot(self.root, self.job)

    def test_legacy_and_binary_roundtrip(self):
        self.path.with_suffix(".meta").unlink()
        metadata = server.get_project(self.job, compact=True)
        mesh = Path(server.get_mesh(self.job).path)
        raw = mesh.read_bytes()
        self.assertEqual(len(raw), metadata["meshBytes"])
        for key, part in self.original["parts"].items():
            self.assertNotIn("vertices", metadata["parts"][key])
            offset, nv, nf = metadata["meshLayout"][key]
            vertices = np.frombuffer(raw, "<f4", nv * 3, offset).reshape(-1, 3)
            faces = np.frombuffer(raw, "<u4", nf * 3, offset + nv * 12).reshape(-1, 3)
            np.testing.assert_array_equal(vertices, np.asarray(part["vertices"], dtype="<f4"))
            np.testing.assert_array_equal(faces, part["faces"])
        mesh.write_bytes(b"short")
        self.assertEqual(Path(server.get_mesh(self.job).path).read_bytes(), raw)

    def test_edit_backup_restore(self):
        before = self.path.read_bytes()
        project = server.Project.model_validate(self.original["project"])
        project.name = "精度测试"
        server.save_project(self.job, project, None)
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(server.projects()[0]["name"], project.name)
        self.assertEqual(server.get_project(self.job, compact=True)["project"]["name"], project.name)
        backup = server.get_project(self.job).body
        self.assertEqual(json.loads(backup), server.read_job(self.job))
        file = self.root / "backup.cad2urdf.json"
        file.write_bytes(backup)
        parts, restored = server.restore(file)
        self.assertEqual(parts, json.loads(before)["parts"])
        self.assertEqual(restored.name, project.name)

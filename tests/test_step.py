import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TopLoc import TopLoc_Location
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

from workbench import step, storage


class StepTests(unittest.TestCase):
    def test_placements_do_not_mutate_cached_mesh(self):
        solid = BRepPrimAPI_MakeCylinder(12, 35).Shape()
        cache = {}
        def extract(shape):
            return step.triangulate(shape, "pin", ["pin"], "#112233", cache, arrays=True)

        first = extract(solid)
        self.assertTrue(cache)
        move = gp_Trsf()
        move.SetTranslation(gp_Vec(125, -50, 75))
        shifted = extract(solid.Moved(TopLoc_Location(move)))
        np.testing.assert_array_equal(shifted["faces"], first["faces"])
        np.testing.assert_allclose(shifted["vertices"], first["vertices"] + [.125, -.05, .075],
                                   rtol=0, atol=1e-15)
        turn = gp_Trsf()
        turn.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(1, 0, 0)), np.pi / 2)
        rotated = extract(solid.Moved(TopLoc_Location(turn)))
        expected = first["vertices"][:, [0, 2, 1]] * [1, -1, 1]
        np.testing.assert_allclose(rotated["vertices"], expected, rtol=0, atol=1e-15)
        np.testing.assert_array_equal(extract(solid)["vertices"], first["vertices"])
        self.assertAlmostEqual(first["volume"], np.pi * .012 ** 2 * .035, places=14)
        self.assertAlmostEqual(first["cylinders"][0]["radius"], .012)

    def test_numpy_snapshot_matches_list_api(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "part.step"
            writer = STEPControl_Writer()
            writer.Transfer(BRepPrimAPI_MakeCylinder(7.123456, 15).Shape(), STEPControl_AsIs)
            writer.Write(str(path))
            parts, project = step.import_step(path, "part", arrays=True)
            full, _ = step.import_step(path, "part")
            snapshot = path.with_suffix(".json")
            storage.create(snapshot, {"parts": parts, "project": project.model_dump()})
            actual = next(iter(json.loads(snapshot.read_bytes())["parts"].values()))
            expected = next(iter(full.values()))
            actual.pop("id")
            expected.pop("id")
            self.assertEqual(actual, expected)

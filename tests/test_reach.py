import unittest

import numpy as np
from trimesh.transformations import rotation_matrix

from workbench.reach import ARM, FINGERS, fit_template, kinematic_path, xyz


class ReachTests(unittest.TestCase):
    def setUp(self):
        self.chain = np.array([
            [.011, 0, .114308], [.011, -.0012, .168058], [.011, -.0004, .27147058],
            [.011, -.0004, .37969573], [.02118758, -.0012, .51072058],
        ])

    def test_forward_inverse_roundtrip(self):
        for distance, tilt in [(.2, 0), (.235, 20)]:
            for z in (.020, .075):
                q = kinematic_path(self.chain, distance, z, tilt)
                self.assertIsNotNone(q)
                pose = np.eye(4)
                for i, angle in enumerate(q[:4]):
                    axis = [0, -1, 0] if i else [0, 0, 1]
                    pose = pose @ rotation_matrix(angle, axis, self.chain[i])
                np.testing.assert_allclose(xyz(pose, self.chain[-1]), [distance, 0, z], atol=1e-8)
                self.assertAlmostEqual(pose[2, 2], -np.cos(np.radians(tilt)))

    def test_unreachable(self):
        for x in (.011, .6):
            self.assertIsNone(kinematic_path(self.chain, x, .02, 20))

    def test_wrist_limit_after_lowering(self):
        self.assertGreater(kinematic_path(self.chain, .2, .075, 0)[3], -1.57)
        self.chain[:, 2] -= .012
        self.assertLess(kinematic_path(self.chain, .2, .075, 0)[3], -1.57)

    def test_template_shift_and_mismatch(self):
        names = ('base_link', *ARM, *FINGERS, 'tcp_link')
        links = [dict(id=n, name=n, parts=[n] if n != 'tcp_link' else []) for n in names]
        def part(n, y):
            return dict(name=n, id=n, center=[0, y, 0], bounds=[[0,y,0],[.01,y+.01,.01]])
        source = dict(project=dict(name='test', links=links),
                      parts={n:part(n, 0) for n in names[:-1]})
        target = dict(project=dict(name='revised', links=[], joints=[]),
                      parts={n:part(n, -.012 if n != 'base_link' else 0) for n in names[:-1]})
        result = fit_template(source, target)
        self.assertEqual(result['offset'], [0, -12, 0])
        self.assertEqual(result['project'].links[-1].origin, (0., -.012, 0.))
        self.assertEqual(result['project'].links[0].origin, (0., 0., 0.))
        target['parts']['link3']['center'][1] += .002
        with self.assertRaises(ValueError):
            fit_template(source, target)

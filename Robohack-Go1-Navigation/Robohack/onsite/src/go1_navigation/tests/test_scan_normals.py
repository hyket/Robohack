"""Native-backend parity. Pass the built .so via GO1_TEST_NATIVE_LIBRARY."""
import os
import unittest

import numpy as np

from T4.core import load_surface_normals, surface_normals_numpy


@unittest.skipUnless(os.getenv('GO1_TEST_NATIVE_LIBRARY'), 'no C++ library specified')
class ScanNormalsTest(unittest.TestCase):
    def test_matches_numpy_on_walls_corners_and_missing_beams(self):
        native = load_surface_normals(os.environ['GO1_TEST_NATIVE_LIBRARY'])
        rng = np.random.default_rng(42)
        x = np.linspace(-3.0, 3.0, 720)
        points = np.column_stack((x, np.maximum(x, 0.0) + rng.normal(0, 0.007, x.size)))
        indices = np.arange(len(points))
        for beams in (
            indices[:0], indices[:1], indices, indices[::3],
            np.delete(indices, np.r_[5:27, 500:540]),
        ):
            with self.subTest(beams=len(beams)):
                expected = surface_normals_numpy(points[beams], beams)
                result = native(points[beams], beams.astype(np.int32))
                np.testing.assert_allclose(result, expected, rtol=0.0, atol=1e-14)

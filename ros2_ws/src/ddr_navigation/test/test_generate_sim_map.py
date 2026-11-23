import importlib.util
import os
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_GENERATOR = os.path.join(
    _HERE, os.pardir, "tools", "generate_sim_map.py"
)


def _load_generator():
    spec = importlib.util.spec_from_file_location(
        "generate_sim_map", _GENERATOR
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gsm = _load_generator()


class TestClassify(unittest.TestCase):
    def test_sample_points(self):
        for x, y, expected, description in gsm.SAMPLE_POINTS:
            with self.subTest(description=description):
                cx, cy = gsm.cell_center(
                    int((x - gsm.ORIGIN_X) / gsm.RESOLUTION),
                    gsm.SIZE - 1 - int((y - gsm.ORIGIN_Y) / gsm.RESOLUTION),
                )
                self.assertEqual(gsm.classify(cx, cy), expected)

    def test_wall_is_one_cell_ring(self):
        # Cell centres next to the inner wall face: 1.975 is the last
        # free centre, 2.025 the only occupied one, 2.075 is outside.
        self.assertEqual(gsm.classify(1.975, 0.0), gsm.FREE)
        self.assertEqual(gsm.classify(2.025, 0.0), gsm.OCCUPIED)
        self.assertEqual(gsm.classify(2.075, 0.0), gsm.UNKNOWN)


class TestRenderedMap(unittest.TestCase):
    def test_render_is_deterministic(self):
        self.assertEqual(gsm.render_pixels(), gsm.render_pixels())

    def test_committed_map_matches_render(self):
        width, height, pixels = gsm.load_pgm(gsm.PGM_PATH)
        self.assertEqual((width, height), (gsm.SIZE, gsm.SIZE))
        self.assertEqual(pixels, gsm.render_pixels())

    def test_verify_passes(self):
        self.assertEqual(gsm.verify(), [])


if __name__ == "__main__":
    unittest.main()

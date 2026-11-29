"""Static checks of the real-robot parameter and launch files.

Plain-text parsing only (no ROS, no PyYAML). Only single-line scalars
and single-line flow lists are parsed; multi-line values are skipped.
"""

import re
import unittest
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
TOP_KEYS = {
    'rtabmap_params': '/rtabmap/rtabmap:',
    'synthetic_grid_params': '/synthetic_grid:',
    'go_to_goal_params': '/go_to_goal:',
}
CONTRACT_KEYS = {
    'rtabmap_params': (
        'frame_id', 'map_frame_id', 'subscribe_rgb', 'subscribe_depth'),
    'synthetic_grid_params': (
        'cloud_topic', 'grid_topic', 'sonar_topics', 'resolution',
        'grid_width', 'grid_height', 'origin_x', 'origin_y'),
    'go_to_goal_params': (
        'grid_topic', 'goal_topic', 'status_topic', 'cmd_vel_topic',
        'sonar_topics'),
}
LAUNCHES = {
    'rtabmap': 'rtabmap_params',
    'synthetic_grid': 'synthetic_grid_params',
    'go_to_goal': 'go_to_goal_params',
}


def config_text(name):
    return (PKG / 'config' / f'{name}.yaml').read_text()


def read_params(name):
    """Map each single-line parameter to its raw value text."""
    params = {}
    for line in config_text(name).splitlines():
        match = re.fullmatch(r'    ([\w/]+):\s*([^#]*?)\s*(#.*)?', line)
        if not match:
            continue
        value = match.group(2)
        if not value or (value.startswith('[') and not value.endswith(']')):
            continue
        params[match.group(1)] = value
    return params


class RealParamsTest(unittest.TestCase):
    def test_top_level_key_is_node_name(self):
        for name, key in TOP_KEYS.items():
            with self.subTest(name=name):
                top = [line.rstrip()
                       for line in config_text(name).splitlines()
                       if line.strip() and not line.startswith((' ', '#'))]
                self.assertEqual(top, [key])

    def test_real_clock(self):
        for name in TOP_KEYS:
            with self.subTest(name=name):
                self.assertEqual(read_params(name)['use_sim_time'], 'false')

    def test_contract_values_match_sim(self):
        for name, keys in CONTRACT_KEYS.items():
            real = read_params(name)
            sim = read_params(f'{name}_sim')
            for key in keys:
                with self.subTest(name=name, key=key):
                    self.assertEqual(real[key], sim[key])

    def test_sonar_offset_lists_have_equal_lengths(self):
        params = read_params('synthetic_grid_params')
        lengths = {
            len(params[key].strip('[]').split(','))
            for key in ('sonar_offset_x', 'sonar_offset_y',
                        'sonar_offset_yaw')
        }
        self.assertEqual(len(lengths), 1)


class RealLaunchTest(unittest.TestCase):
    def launch_text(self, name):
        return (PKG / 'launch' / f'{name}.launch.py').read_text()

    def test_defaults(self):
        for launch, params in LAUNCHES.items():
            with self.subTest(launch=launch):
                text = self.launch_text(launch)
                self.assertIn(f"'{params}.yaml'", text)
                self.assertNotIn('_sim.yaml', text)
                self.assertRegex(
                    text, r"'use_sim_time',\s*default_value='false'")

    def test_database_is_kept_on_start(self):
        self.assertNotIn('--delete_db_on_start', self.launch_text('rtabmap'))


if __name__ == '__main__':
    unittest.main()

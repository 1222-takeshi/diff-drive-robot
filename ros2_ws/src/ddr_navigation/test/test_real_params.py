"""Static checks of the real-robot parameter and launch files.

Plain-text parsing only (no ROS, no PyYAML). General parameter checks
read single-line values. Sonar checks also read wrapped flow lists.
"""

import math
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


def read_flow_list(name, key):
    """Return the elements of a flat, unquoted flow list as strings."""
    text = re.sub(r'#[^\n]*', '', config_text(name))
    match = re.search(rf'^    {re.escape(key)}:[ \t]*\[([^\[\]]*)\]',
                      text, re.MULTILINE)
    if not match:
        raise AssertionError(f'{name}.yaml: expected a flow list for {key}')

    items = match.group(1).strip().removesuffix(',')
    return [item.strip() for item in items.split(',')] if items else []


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
        name = 'synthetic_grid_params'
        count = len(read_flow_list(name, 'sonar_topics'))
        for key in ('sonar_offset_x', 'sonar_offset_y', 'sonar_offset_yaw',
                    'sonar_offset_tilt'):
            with self.subTest(key=key):
                self.assertEqual(len(read_flow_list(name, key)), count)

    def test_sonar_offset_tilt_matches_sim_and_mounting_design(self):
        key = 'sonar_offset_tilt'
        real = [float(value) for value in read_flow_list('synthetic_grid_params', key)]
        sim = [float(value) for value in read_flow_list('synthetic_grid_params_sim', key)]
        self.assertEqual(real, sim)

        # Both YAML comments and docs/sim-cam-sonar-mounting.md specify
        # a mounting tilt of 7 degrees upward for all three sonars.
        for index, value in enumerate(real):
            with self.subTest(index=index):
                self.assertAlmostEqual(value, math.radians(7.0))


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

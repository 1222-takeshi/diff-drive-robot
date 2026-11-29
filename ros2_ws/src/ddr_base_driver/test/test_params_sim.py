import re
import unittest
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
URDF = PKG.parent / 'ddr_description' / 'urdf' / 'ddr.urdf.xacro'


def literal(token, bare_is_str=False):
    """Return (type, value) of a scalar literal, or None if it is not one."""
    token = token.strip()
    if re.fullmatch(r'''(["']).*\1''', token):
        return str, token[1:-1]
    if token in ('true', 'True', 'false', 'False'):
        return bool, token.lower() == 'true'
    if re.fullmatch(r'[-+]?\d+', token):
        return int, int(token)
    if re.fullmatch(r'[-+]?\d*\.\d+|[-+]?\d+\.\d*', token):
        return float, float(token)
    if bare_is_str and re.fullmatch(r'\w+', token):
        return str, token
    return None


def read_params(name):
    params = {}
    for line in (PKG / 'config' / name).read_text().splitlines():
        m = re.fullmatch(r'    (\w+):\s*([^#]*?)\s*(#.*)?', line)
        if m:
            params[m.group(1)] = literal(m.group(2), bare_is_str=True)
    return params


def declared_defaults():
    src = (PKG / 'ddr_base_driver' / 'base_driver_node.py').read_text()
    found = re.findall(r"declare_parameter\('(\w+)',\s*(.+)\)\s*$", src, re.M)
    return {key: literal(default) for key, default in found}


class ParamsSimTest(unittest.TestCase):
    def test_sim_values(self):
        self.assertEqual(read_params('params_sim.yaml'), {
            'wheel_separation': (float, 0.12873), 'wheel_radius': (float, 0.0335915),
            'encoder_slits': (int, 20), 'firmware_encoder_slits': (int, 24),
            'odom_source': (str, 'encoder'), 'yaw_source': (str, 'imu'),
            'reset_odom_on_sim_reset': (bool, True),
            'odom_rate_hz': (float, 20.0), 'max_linear_speed': (float, 0.2111),
        })

    def test_yaml_hierarchy(self):
        text = (PKG / 'config' / 'params_sim.yaml').read_text()
        lines = [l for l in text.splitlines()
                 if l.strip() and not l.lstrip().startswith('#')]
        self.assertEqual(lines[:2], ['base_driver:', '  ros__parameters:'])
        for line in lines[2:]:
            self.assertRegex(line, r'^    \w+: \S.*$')

    def test_node_name_matches_launch(self):
        launch = (PKG / 'launch' / 'base_driver.launch.py').read_text()
        self.assertIn("name='base_driver'", launch)

    def test_keys_are_declared_with_matching_types(self):
        declared = declared_defaults()
        for key, value in read_params('params_sim.yaml').items():
            self.assertIn(key, declared)
            self.assertIsNotNone(declared[key], key)
            self.assertIs(value[0], declared[key][0], key)

    def test_no_tcp_keys(self):
        params = read_params('params_sim.yaml')
        self.assertNotIn('tcp_host', params)
        self.assertNotIn('tcp_port', params)

    def test_installed_by_setup(self):
        setup_py = (PKG / 'setup.py').read_text()
        self.assertIn("'config/params_sim.yaml'", setup_py)
        self.assertIn("'config/params.yaml'", setup_py)

    def test_wheel_separation_matches_urdf(self):
        urdf = re.search(r'name="wheel_separation"\s+value="([^"]+)"', URDF.read_text())
        self.assertEqual(read_params('params_sim.yaml')['wheel_separation'][1],
                         float(urdf.group(1)))

    def test_real_params_unchanged(self):
        real = read_params('params.yaml')
        self.assertEqual(real['wheel_separation'], (float, 0.14))
        self.assertNotIn('odom_source', real)


if __name__ == '__main__':
    unittest.main()

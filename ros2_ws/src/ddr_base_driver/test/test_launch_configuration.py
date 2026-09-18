import unittest
from pathlib import Path
import sys


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from ddr_base_driver.config import tcp_parameters_from_environment


LAUNCH_FILE = PACKAGE_ROOT / "launch" / "base_driver.launch.py"
NODE_FILE = PACKAGE_ROOT / "ddr_base_driver" / "base_driver_node.py"
PACKAGE_MANIFEST = PACKAGE_ROOT / "package.xml"
PARAMS_FILE = PACKAGE_ROOT / "config" / "params.yaml"


class TestLaunchConfiguration(unittest.TestCase):
    def test_launch_uses_ros2_package_share_substitution(self):
        source = LAUNCH_FILE.read_text()

        self.assertIn("FindPackageShare", source)
        self.assertIn("PathJoinSubstitution", source)
        self.assertNotIn("$(find", source)
        self.assertIn("'config', 'params.yaml'", source)

    def test_tcp_parameters_do_not_override_environment_defaults(self):
        source = PARAMS_FILE.read_text()

        self.assertNotRegex(source, r"(?m)^\s*tcp_host\s*:")
        self.assertNotRegex(source, r"(?m)^\s*tcp_port\s*:")

        node_source = NODE_FILE.read_text()
        self.assertIn("tcp_parameters_from_environment()", node_source)

    def test_tcp_environment_values_are_resolved(self):
        self.assertEqual(tcp_parameters_from_environment({}), ("", 0))
        self.assertEqual(
            tcp_parameters_from_environment({
                "PICO_TCP_HOST": "pico.example",
                "PICO_TCP_PORT": "9000",
            }),
            ("pico.example", 9000),
        )

    def test_manifest_declares_launch_runtime_dependencies(self):
        source = PACKAGE_MANIFEST.read_text()

        self.assertIn("<exec_depend>launch</exec_depend>", source)
        self.assertIn("<exec_depend>launch_ros</exec_depend>", source)


if __name__ == "__main__":
    unittest.main()

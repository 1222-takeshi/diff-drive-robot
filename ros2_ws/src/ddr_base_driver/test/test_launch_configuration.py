import unittest
from pathlib import Path
import sys


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))

from ddr_base_driver.config import (
    driver_parameter_overrides,
    split_pico_tcp,
    tcp_parameters_from_environment,
)


LAUNCH_FILE = PACKAGE_ROOT / "launch" / "base_driver.launch.py"
NODE_FILE = PACKAGE_ROOT / "ddr_base_driver" / "base_driver_node.py"
PACKAGE_MANIFEST = PACKAGE_ROOT / "package.xml"
PARAMS_FILE = PACKAGE_ROOT / "config" / "params.yaml"
SRC_ROOT = PACKAGE_ROOT.parent
DISPLAY_LAUNCH = SRC_ROOT / "ddr_description" / "launch" / "display.launch.py"
ROBOT_LAUNCH = SRC_ROOT / "ddr_bringup" / "launch" / "robot.launch.py"
SIM_LAUNCH = SRC_ROOT / "ddr_bringup" / "launch" / "sim.launch.py"
REPO_ROOT = SRC_ROOT.parents[1]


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

    def test_split_pico_tcp(self):
        self.assertEqual(split_pico_tcp("host.docker.internal:9000"), ("host.docker.internal", 9000))
        self.assertEqual(split_pico_tcp(" 127.0.0.1:1 "), ("127.0.0.1", 1))
        self.assertEqual(split_pico_tcp("pico:65535"), ("pico", 65535))
        for empty in ("", "  ", None):
            self.assertIsNone(split_pico_tcp(empty))
        for bad in ("abc", ":9000", "pico:", "pico:x", "pico:+90", "pico:0", "pico:65536"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                split_pico_tcp(bad)

    def test_driver_parameter_overrides(self):
        self.assertEqual(driver_parameter_overrides("false", ""), {"use_sim_time": False})
        self.assertEqual(
            driver_parameter_overrides("True", "127.0.0.1:9000"),
            {"use_sim_time": True, "tcp_host": "127.0.0.1", "tcp_port": 9000},
        )
        for args in (("yes", ""), ("false", "abc")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                driver_parameter_overrides(*args)

    def test_launch_files_forward_sim_time_params_file_and_pico_tcp(self):
        driver = LAUNCH_FILE.read_text()
        for name in ("'use_sim_time'", "'params_file'", "'pico_tcp'", "driver_parameter_overrides"):
            self.assertIn(name, driver)
        self.assertIn("EnvironmentVariable('PICO_TCP', default_value='')", driver)

        display = DISPLAY_LAUNCH.read_text()
        self.assertEqual(display.count("'use_sim_time': use_sim_time"), 2)

        robot = ROBOT_LAUNCH.read_text()
        for name in ("'use_sim_time': use_sim_time", "'params_file': LaunchConfiguration('params_file')",
                     "'pico_tcp': LaunchConfiguration('pico_tcp')"):
            self.assertIn(name, robot)

    def test_sim_launch_fixes_sim_time_and_sim_params(self):
        sim = SIM_LAUNCH.read_text()

        self.assertIn("'launch', 'robot.launch.py'", sim)
        self.assertIn("'use_sim_time': 'true'", sim)
        self.assertIn("'config', 'params_sim.yaml'", sim)
        self.assertIn("'pico_tcp': LaunchConfiguration('pico_tcp')", sim)
        self.assertIn("'PICO_TCP', default_value='host.docker.internal:9000'", sim)

    def test_robot_description_is_passed_as_string(self):
        # Without value_type=str launch_ros parses the URDF text as YAML ("a: b" in a comment breaks it).
        display = DISPLAY_LAUNCH.read_text()
        self.assertIn("from launch_ros.parameter_descriptions import ParameterValue", display)
        self.assertRegex(display, r"'robot_description': ParameterValue\(\s*Command\(\['xacro ', urdf_path\]\), value_type=str\)")

    def test_compose_keeps_legacy_tcp_variables_during_transition(self):
        compose = (REPO_ROOT / "docker" / "docker-compose.yml").read_text()
        for line in ("PICO_TCP=host.docker.internal:9000", "PICO_TCP_HOST=host.docker.internal",
                     "PICO_TCP_PORT=9000"):
            self.assertIn(line, compose)

    def test_dockerfile_installs_xacro(self):
        self.assertIn("ros-jazzy-xacro", (REPO_ROOT / "docker" / "Dockerfile").read_text())

    def test_manifest_declares_launch_runtime_dependencies(self):
        source = PACKAGE_MANIFEST.read_text()

        self.assertIn("<exec_depend>launch</exec_depend>", source)
        self.assertIn("<exec_depend>launch_ros</exec_depend>", source)


if __name__ == "__main__":
    unittest.main()

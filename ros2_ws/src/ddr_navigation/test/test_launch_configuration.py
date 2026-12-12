import runpy
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


LAUNCH_FILE = Path(__file__).resolve().parents[1] / "launch" / "slam.launch.py"


class TestSlamLaunchConfiguration(unittest.TestCase):
    def test_sim_time_default_and_override_reach_both_nodes(self):
        modules = {
            "launch": SimpleNamespace(LaunchDescription=list),
            "launch.actions": SimpleNamespace(
                DeclareLaunchArgument=lambda name, default_value, **kwargs: (name, default_value),
                IncludeLaunchDescription=None,
            ),
            "launch.launch_description_sources": SimpleNamespace(PythonLaunchDescriptionSource=None),
            "launch.substitutions": SimpleNamespace(
                LaunchConfiguration=lambda name: SimpleNamespace(perform=lambda context: context[name]),
                PathJoinSubstitution=tuple,
            ),
            "launch_ros.actions": SimpleNamespace(Node=dict),
            "launch_ros.substitutions": SimpleNamespace(FindPackageShare=str),
        }
        with patch.dict(sys.modules, modules):
            actions = runpy.run_path(str(LAUNCH_FILE))["generate_launch_description"]()

        defaults = dict(action for action in actions if isinstance(action, tuple))
        self.assertEqual(defaults.get("use_sim_time"), "false")

        nodes = {action["package"]: action for action in actions if isinstance(action, dict)}
        for overrides, expected in (({}, "false"), ({"use_sim_time": "true"}, "true")):
            context = {**defaults, **overrides}
            for package in ("slam_toolbox", "ydlidar_ros2_driver"):
                with self.subTest(package=package, overrides=overrides):
                    parameters = {}
                    for entry in nodes[package]["parameters"]:
                        if isinstance(entry, dict):
                            parameters.update(entry)
                    self.assertIn("use_sim_time", parameters)
                    self.assertEqual(parameters["use_sim_time"].perform(context), expected)

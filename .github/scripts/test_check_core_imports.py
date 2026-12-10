"""Run the core policy checker against small synthetic source trees."""

from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


CHECKER = Path(__file__).with_name("check_core_imports.py")


class CoreImportCheckTest(unittest.TestCase):
    def run_check(self, files):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name, source in files.items():
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(source, encoding="utf-8")
            return subprocess.run(
                [sys.executable, str(CHECKER), str(root)],
                capture_output=True,
                text=True,
                check=False,
            )

    def test_empty_tree_passes(self):
        self.assertEqual(self.run_check({}).returncode, 0)

    def test_python_alias_and_from_imports_fail(self):
        result = self.run_check({
            "world_model/ego_state/ego_state/core/nested/sample.py":
                "import math, rclpy as ros\nfrom geometry_msgs.msg import Pose\n",
        })
        self.assertEqual(result.returncode, 1)
        self.assertIn("sample.py:1: rclpy", result.stdout)
        self.assertIn("sample.py:2: geometry_msgs.msg", result.stdout)

    def test_cpp_includes_fail(self):
        result = self.run_check({
            "map/lane_map/include/lane_map/core/types.hpp":
                '/* ignore this line */\n# include "nav_msgs/msg/path.hpp"\n'
                '#include <rclcpp/rclcpp.hpp>\n',
        })
        self.assertEqual(result.returncode, 1)
        self.assertIn("types.hpp:2: nav_msgs/msg/path.hpp", result.stdout)
        self.assertIn("types.hpp:3: rclcpp/rclcpp.hpp", result.stdout)

    def test_wrappers_comments_and_strings_are_allowed(self):
        result = self.run_check({
            "pkg/ros/node.py": "import rclpy\n",
            "pkg/core/demo.py": '# import rclpy\ns = "from std_msgs import msg"\n',
            "pkg/core/demo.hpp": "/*\n #include <rclcpp/rclcpp.hpp>\n*/\n",
            "pkg/core/README.md": 'from sensor_msgs.msg import Imu\n',
        })
        self.assertEqual(result.returncode, 0, result.stdout)

    def test_malformed_core_python_fails(self):
        result = self.run_check({"pkg/core/demo.py": "def broken(:\n"})
        self.assertNotEqual(result.returncode, 0)


if __name__ == "__main__":
    unittest.main()

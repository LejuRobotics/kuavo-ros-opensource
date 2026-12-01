"""SDK message preparation tests; no ROS installation is required."""
import contextlib
import importlib.util
import io
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

PACKAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "prepare_sdk_messages", PACKAGE / "scripts/prepare_sdk_messages.py")
prepare = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prepare)


class SdkMessages(unittest.TestCase):
    def test_refresh_dereferences_links_and_removes_stale_messages(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            original = root / "src/kuavo_humanoid_sdk/kuavo_humanoid_sdk/msg"
            original.mkdir(parents=True)
            (original / "__init__.py").write_text('raise RuntimeError("5W catkin loader must not be copied")')
            msg_init = root / "src/openlet_4pro_overlay/src/kuavo_humanoid_sdk/kuavo_humanoid_sdk/msg/__init__.py"
            msg_init.parent.mkdir(parents=True)
            msg_init.write_text("# preserved")
            (original / "5w_only.py").write_text("# untouched")
            setup = root / "src/openlet_4pro_overlay/src/kuavo_humanoid_sdk/setup.py"
            setup.parent.mkdir(parents=True, exist_ok=True)
            setup.write_text("# fixture")
            destination = root / ".competition/sdk/kuavo_humanoid_sdk/msg"
            destination.mkdir(parents=True)
            (destination / "__init__.py").write_text("# preserved")
            for name in prepare.MESSAGE_PACKAGES:
                source = root / ".competition/devel/.private" / name / "lib/python3/dist-packages" / name
                for relative in ("__init__.py", "msg/__init__.py", "srv/__init__.py"):
                    path = source / relative
                    path.parent.mkdir(parents=True, exist_ok=True)
                    path.write_text("")
                generated = root / (name + "_generated.py")
                generated.write_text("value = 42")
                (source / "msg/_example.py").symlink_to(generated)
                (destination / name).mkdir()
                (destination / name / "_obsolete.py").write_text("old")
            with contextlib.redirect_stdout(io.StringIO()):
                prepare.prepare_sdk_messages(root)
                prepare.prepare_sdk_messages(root)
            for name in prepare.MESSAGE_PACKAGES:
                self.assertFalse((destination / name / "_obsolete.py").exists())
                copied = destination / name / "msg/_example.py"
                self.assertFalse(copied.is_symlink())
                self.assertEqual(copied.read_text(), "value = 42")
                self.assertEqual((destination / name / "__init__.py").read_text(), prepare.PACKAGE_INIT)
            self.assertEqual((destination / "__init__.py").read_text(), "# preserved")
            self.assertEqual((original / "5w_only.py").read_text(), "# untouched")
            self.assertFalse((destination / "5w_only.py").exists())
            merged = root / "release-devel"
            for name in prepare.MESSAGE_PACKAGES:
                source = root / ".competition/devel/.private" / name / "lib/python3/dist-packages" / name
                shutil.copytree(source, merged / "lib/python3/dist-packages" / name)
            release_sdk = root / "installed/4pro/sdk"
            prepare.prepare_sdk_messages(root, merged, release_sdk)
            self.assertTrue((release_sdk / "kuavo_humanoid_sdk/msg/kuavo_msgs/msg/_example.py").is_file())
            # Reject missing input before removing an already prepared package.
            shutil.rmtree(root / ".competition/devel/.private/ocs2_msgs")
            with self.assertRaises(FileNotFoundError):
                prepare.prepare_sdk_messages(root)
            self.assertTrue((destination / "kuavo_msgs/msg/_example.py").is_file())

    def test_packaging_rejects_missing_messages(self):
        with tempfile.TemporaryDirectory() as directory:
            setup = Path(directory) / "setup.py"
            shutil.copy2(PACKAGE.parents[1] / "src/openlet_4pro_overlay/src/kuavo_humanoid_sdk/setup.py", setup)
            result = subprocess.run([sys.executable, str(setup), "--name"],
                                    capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Run ./run_sim_competition.sh build", result.stderr)


if __name__ == "__main__":
    unittest.main()

"""Build reuse contracts; isolated files, no Docker or real controller build."""
import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[1] / "scripts/build_workspace.py"
spec = importlib.util.spec_from_file_location("competition_build_workspace", SCRIPT)
build = importlib.util.module_from_spec(spec)
spec.loader.exec_module(build)


class BuildReuse(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        subprocess.run(["git", "init", "-q", str(self.root)], check=True)
        marker = self.root / "src/humanoid-control/humanoid_interface/package.xml"
        marker.parent.mkdir(parents=True)
        marker.write_text("native source fixture")
        self.cpp = self.root / "src/example/main.cpp"
        self.cpp.parent.mkdir(parents=True)
        self.cpp.write_text("int main() { return 0; }\n")
        for name in ("action.py", "README.md"):
            (self.cpp.parent / name).write_text("original")
        subprocess.run(["git", "add", "src"], cwd=self.root, check=True)
        self.profile = self.root / ".catkin_tools/profiles/competition/config.yaml"
        self.profile.parent.mkdir(parents=True)
        self.profile.write_text("cmake_args: []\n")
        for name in build.REQUIRED:
            path = self.root / ".competition/devel" / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("built artifact")
        (self.root / "src/openlet_4pro_overlay").mkdir(parents=True)
        (self.root / "src/openlet_4pro_overlay/manifest.json").write_text('{"source_commit":"fixture"}')
        self.record = self.root / ".competition/build-state.json"
        self.env = {"image": "sha256:one", "compiler": "9"}
        self.saved = dict(version=1, inputs=build.inputs(self.root), environment=self.env,
                          artifacts=build.artifacts(self.root), profile=build.digest(self.profile))
        self.record.write_text(json.dumps(self.saved))
        # Keep real Git reads while mocking the commands that would compile.
        def output(argv, **kwargs):
            with subprocess.Popen(argv, stdout=subprocess.PIPE, **kwargs) as process:
                data, _ = process.communicate()
                if process.returncode:
                    raise subprocess.CalledProcessError(process.returncode, argv)
                return data
        read_commands = patch.object(build.subprocess, "check_output", side_effect=output)
        read_commands.start()
        self.addCleanup(read_commands.stop)
        self.stdout = contextlib.redirect_stdout(io.StringIO())
        self.stdout.__enter__()
        self.addCleanup(self.stdout.__exit__, None, None, None)

    def execute(self, compile=False):
        with patch.object(build, "environment", return_value=self.env):
            return build.execute(self.root, "sha256:one", compile, jobs=2)

    def test_stripped_build_requires_verified_4pro_underlay(self):
        (self.root / "src/humanoid-control/humanoid_interface/package.xml").unlink()
        with self.assertRaisesRegex(RuntimeError, "installed/4pro"):
            self.execute()
        for name in build.release_bundle.REQUIRED:
            path = self.root / "installed/4pro" / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("release fixture")
        with patch.object(build.release_bundle.subprocess, "check_output", return_value=b"fixture"):
            build.release_bundle.create(self.root)
        (self.root / ".competition/devel/lib/libhumanoid_wbc.so").unlink()
        with patch.object(build.subprocess, "run") as run:
            self.assertEqual(self.execute(True), 0)
        command = run.call_args_list[0].args[0]
        self.assertEqual(command[command.index("--extend") + 1], str(self.root / "installed/4pro"))

    def test_5w_generated_asset_path_does_not_invalidate_4pro_build(self):
        generated = self.root / "src" / build.GENERATED
        generated.parent.mkdir(parents=True)
        generated.write_text("5W generated path")
        self.assertEqual(self.execute(), 0)

    def test_source_archive_without_git_has_build_fingerprint(self):
        import shutil
        shutil.rmtree(self.root / ".git")
        self.assertEqual(build.inputs(self.root)["src/example/main.cpp"], build.digest(self.cpp))

    def test_native_build_uses_ros_underlay_without_prebuilt_controller_package(self):
        self.cpp.write_text("changed")
        with patch.object(build.subprocess, "run") as run:
            self.assertEqual(self.execute(True), 0)
        command = run.call_args_list[0].args[0]
        self.assertEqual(command[command.index("--extend") + 1], "/opt/ros/noetic")
        self.assertFalse((self.root / "installed/4pro").exists())

    def test_missing_native_library_cannot_be_satisfied_by_old_prebuilt_copy(self):
        name = "lib/libhumanoid_wbc.so"
        (self.root / ".competition/devel" / name).unlink()
        old = self.root / "installed/4pro" / name
        old.parent.mkdir(parents=True)
        old.write_text("unrelated ABI")
        self.assertEqual(self.execute(), 1)

    def test_runtime_python_and_document_changes_reuse_without_build(self):
        for name in ("action.py", "README.md"):
            (self.cpp.parent / name).write_text("changed")
        with patch.object(build.subprocess, "run") as run:
            self.assertEqual(self.execute(), 0)
            self.assertEqual(self.execute(True), 0)
            run.assert_not_called()

    def test_content_changes_are_detected_even_with_preserved_mtime(self):
        stat = self.cpp.stat()
        self.cpp.write_text("int main() { return 1; }\n")
        os.utime(self.cpp, ns=(stat.st_atime_ns, stat.st_mtime_ns))
        with patch.object(build.subprocess, "run") as run:
            self.assertEqual(self.execute(), 1)
            run.assert_not_called()
        self.assertEqual(json.loads(self.record.read_text()), self.saved)

    def test_added_removed_headers_messages_and_build_files_need_build(self):
        for name in ("new.hpp", "new.msg", "CMakeLists.txt", "setup.py"):
            path = self.cpp.parent / name
            path.write_text("new")
            self.assertEqual(self.execute(), 1)
            path.unlink()
            self.assertEqual(self.execute(), 0)
        self.cpp.unlink()
        self.assertEqual(self.execute(), 1)

    def test_missing_artifact_profile_and_changed_environment_are_rejected(self):
        path = self.root / ".competition/devel" / build.REQUIRED[1]
        path.unlink()
        self.assertEqual(self.execute(), 1)
        path.write_text("built artifact")
        self.profile.write_text("changed")
        self.assertEqual(self.execute(), 1)
        self.profile.write_text("cmake_args: []\n")
        self.env = {"image": "sha256:two", "compiler": "9"}
        self.assertEqual(self.execute(), 1)

    def test_missing_or_corrupt_record_requires_build_without_deleting_outputs(self):
        for content in (None, "{bad", "[]"):
            if content is None:
                self.record.unlink()
            else:
                self.record.write_text(content)
            self.assertEqual(self.execute(), 1)
            self.assertTrue((self.root / ".competition/devel/setup.bash").is_file())

    def test_unknown_partial_cache_rebuilds_even_with_preserved_source_mtime(self):
        self.record.unlink()
        output = self.root / "compiled"
        output.write_text("stale object from another source view")
        (self.root / "Makefile").write_text(
            "all: compiled\ncompiled: " + str(self.cpp) + "\n\tcp " + str(self.cpp) + " compiled\n")
        with patch.object(build.subprocess, "run") as run:
            self.assertEqual(self.execute(True), 0)
        command = run.call_args_list[1].args[0]
        flags = command[command.index("--make-args") + 1:]
        subprocess.run(["make", *flags], cwd=self.root, check=True, stdout=subprocess.PIPE)
        self.assertEqual(output.read_bytes(), self.cpp.read_bytes())
        self.assertFalse(any("clean" in call.args[0] for call in run.call_args_list))
        self.assertEqual(self.execute(), 0)

    def test_incremental_build_uses_native_cache_and_refreshes_record(self):
        self.cpp.write_text("int main() { return 2; }\n")
        with patch.object(build.subprocess, "run") as run:
            self.assertEqual(self.execute(True), 0)
        command = run.call_args_list[1].args[0]
        self.assertEqual(command[:2], ["catkin", "build"])
        self.assertIn("--force-cmake", command)
        self.assertIn("-W", command)
        self.assertIn(str(self.cpp), command)
        self.assertNotIn("-B", command)
        self.assertFalse(any("clean" in call.args[0] for call in run.call_args_list))
        self.assertEqual(self.execute(), 0)

    def test_changed_content_rebuilds_through_recursive_make(self):
        output = self.root / "compiled"
        output.write_bytes(self.cpp.read_bytes())
        (self.root / "Makefile").write_text("all:\n\t$(MAKE) -f child.mk\n")
        (self.root / "child.mk").write_text(
            "all: compiled\ncompiled: " + str(self.cpp) + "\n\tcp " + str(self.cpp) + " compiled\n")
        stamp = self.cpp.stat()
        self.cpp.write_text("int main() { return 3; }\n")
        os.utime(self.cpp, ns=(stamp.st_atime_ns, stamp.st_mtime_ns))
        with patch.object(build.subprocess, "run") as run:
            self.assertEqual(self.execute(True), 0)
        command = run.call_args_list[1].args[0]
        flags = command[command.index("--make-args") + 1:]
        subprocess.run(["make", *flags], cwd=self.root, env=run.call_args_list[1].kwargs["env"],
                       check=True, stdout=subprocess.PIPE)
        self.assertEqual(output.read_bytes(), self.cpp.read_bytes())

    def test_missing_output_is_repaired_incrementally(self):
        path = self.root / ".competition/devel" / build.REQUIRED[1]
        path.unlink()
        def repair(*_args, **_kwargs):
            path.write_text("built artifact")
        with patch.object(build.subprocess, "run", side_effect=repair) as run:
            self.assertEqual(self.execute(True), 0)
        self.assertNotIn("-B", run.call_args_list[1].args[0])
        self.assertEqual(self.execute(), 0)

    def test_failed_build_invalidates_success_record(self):
        self.cpp.write_text("changed")
        with patch.object(build.subprocess, "run", side_effect=subprocess.CalledProcessError(1, "catkin")):
            with self.assertRaises(subprocess.CalledProcessError):
                self.execute(True)
        self.assertFalse(self.record.exists())
        self.assertTrue((self.root / ".competition/devel/setup.bash").exists())

    def test_edit_during_build_cannot_be_recorded_as_success(self):
        self.cpp.write_text("before")
        def editing(*_args, **_kwargs):
            self.cpp.write_text("during")
        with patch.object(build.subprocess, "run", side_effect=editing):
            with self.assertRaisesRegex(RuntimeError, "构建期间"):
                self.execute(True)
        self.assertFalse(self.record.exists())

    def test_recreated_container_same_image_is_reusable(self):
        # Container names/IDs and BAG mount paths are deliberately absent.
        self.assertEqual(self.execute(), 0)
        self.assertNotIn("container", self.saved["environment"])
        self.assertNotIn("collect", self.saved["environment"])


if __name__ == "__main__":
    unittest.main()

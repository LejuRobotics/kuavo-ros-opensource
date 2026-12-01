"""Package install reuse and failure handling; compiler integration is tested separately."""
import json
import os
import shutil
import subprocess
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/robot_competition/scripts'))
import install_4pro as exporter
import release_bundle


class PackageRelease(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        marker = self.root / 'src/humanoid-control/humanoid_interface/package.xml'
        marker.parent.mkdir(parents=True)
        marker.touch()
        self.prefix = self.root / 'installed/4pro'
        for name in release_bundle.REQUIRED:
            file = self.prefix / name
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_text('original')
        with patch.object(release_bundle.subprocess, 'check_output', return_value=b'fixture'):
            release_bundle.create(self.root, input_digest='inputs')

    def test_valid_bundle_reuses_without_building(self):
        with patch.object(exporter, 'fingerprint', return_value='inputs'), \
             patch.object(exporter.subprocess, 'run') as run, \
             patch.object(exporter.subprocess, 'check_output', return_value=b'new-revision'):
            exporter.install(self.root, self.root / 'build', self.prefix)
            run.assert_not_called()
        self.assertFalse((self.root / 'build').exists())
        self.assertEqual(json.loads((self.prefix / 'release.json').read_text())['revision'], 'new-revision')

    def test_stale_and_damaged_bundles_are_not_reused(self):
        self.assertTrue(exporter.reusable(self.root, self.prefix, 'inputs'))
        self.assertFalse(exporter.reusable(self.root, self.prefix, 'new-inputs'))
        (self.prefix / release_bundle.REQUIRED[0]).write_text('corrupt')
        self.assertFalse(exporter.reusable(self.root, self.prefix, 'inputs'))

    def test_build_failure_keeps_previous_bundle_and_cleans_workspace(self):
        binary = self.root / 'build'
        before = (self.prefix / 'release.json').read_bytes()
        with patch.object(exporter, 'fingerprint', return_value='changed'), \
             patch.object(exporter, 'prepare', side_effect=RuntimeError('source failure')):
            with self.assertRaisesRegex(RuntimeError, 'source failure'):
                exporter.install(self.root, binary, self.prefix)
        self.assertEqual((self.prefix / 'release.json').read_bytes(), before)
        self.assertEqual(list(binary.iterdir()), [])

    def test_atomic_publish_restores_previous_bundle_on_rename_failure(self):
        pending = self.root / 'pending'
        pending.mkdir()
        (pending / 'new').touch()
        previous = self.root / 'previous'
        original = Path.rename
        def rename(path, target):
            if path == pending:
                raise OSError('rename failed')
            return original(path, target)
        with patch.object(Path, 'rename', rename):
            with self.assertRaisesRegex(OSError, 'rename failed'):
                exporter.publish(pending, self.prefix, previous)
        self.assertTrue((self.prefix / 'release.json').is_file())
        self.assertFalse(previous.exists())

    def test_publish_replaces_only_4pro_prefix(self):
        five_w = self.prefix.parent / '5w-library.so'
        five_w.write_text('5W')
        pending = self.root / 'pending'
        pending.mkdir()
        (pending / 'new').touch()
        exporter.publish(pending, self.prefix, self.root / 'previous')
        self.assertTrue((self.prefix / 'new').is_file())
        self.assertEqual(five_w.read_text(), '5W')

    def test_public_gate_rejects_missing_damaged_and_stale_bundles(self):
        (self.root / 'src/humanoid-control/humanoid_interface/package.xml').unlink()
        with patch.dict(exporter.os.environ, {'CI_COMMIT_SHA': 'fixture'}):
            release_bundle.check_public(self.root)
        with patch.dict(exporter.os.environ, {'CI_COMMIT_SHA': 'different'}):
            with self.assertRaisesRegex(RuntimeError, 'CI'):
                release_bundle.check_public(self.root)
        with patch.dict(exporter.os.environ, {'CI_COMMIT_SHA': ''}):
            (self.prefix / release_bundle.REQUIRED[0]).write_text('damaged')
            with self.assertRaises(RuntimeError):
                release_bundle.check_public(self.root)
            (self.prefix / 'release.json').unlink()
            with self.assertRaises(RuntimeError):
                release_bundle.check_public(self.root)

    def test_full_source_build_does_not_require_release_bundle(self):
        (self.prefix / 'release.json').unlink()
        release_bundle.check_public(self.root)

    def test_export_cache_tracks_installed_resources_and_compiler_flags(self):
        for name in ('scripts/install_4pro.py', 'cmake/install_4pro.cmake.in'):
            path = self.root / 'src/robot_competition' / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.touch()
        resource = self.root / 'src/humanoid-control/humanoid_estimation/params/ekf.yaml'
        resource.parent.mkdir(parents=True)
        resource.write_text('before')
        with patch.object(exporter, 'inputs', return_value={}), \
             patch.object(exporter.subprocess, 'check_output', return_value=b'compiler-and-packages'):
            before = exporter.fingerprint(self.root)
            resource.write_text('after')
            after = exporter.fingerprint(self.root)
            self.assertNotEqual(before, after)
            with patch.dict(exporter.os.environ, {'CXXFLAGS': '-DCHANGED'}):
                self.assertNotEqual(after, exporter.fingerprint(self.root))

    @unittest.skipUnless(shutil.which('cmake'), 'CMake is required for dependency selection checks')
    def test_cmake_prefix_is_only_added_to_stripped_5w_sources(self):
        helper = self.root / 'src/kuavo_common/cmake/kuavo_installed.cmake'
        helper.parent.mkdir(parents=True)
        shutil.copy2(ROOT / 'src/kuavo_common/cmake/kuavo_installed.cmake', helper)
        (self.root / 'installed/setup.bash').touch()
        script = self.root / 'check.cmake'
        result = self.root / 'prefix.txt'
        def check(include, defined=True):
            script.write_text(('set(CMAKE_PREFIX_PATH /opt/ros/noetic)\n' if defined else '') + 'include("' + str(include) +
                              '")\nfile(WRITE "' + str(result) + '" "${CMAKE_PREFIX_PATH}")\n')
            subprocess.run(['cmake', '-P', str(script)], check=True)
            return result.read_text()
        self.assertEqual(check(helper), '/opt/ros/noetic')
        (self.root / 'src/humanoid-control/humanoid_interface/package.xml').unlink()
        self.assertEqual(check(helper), '/opt/ros/noetic;' + str(self.root / 'installed'))
        with patch.dict(os.environ, {'CMAKE_PREFIX_PATH': '/devel:/opt/ros/noetic'}):
            self.assertEqual(check(helper, False), '/devel;/opt/ros/noetic;' + str(self.root / 'installed'))
        composed = self.root / '.competition/src/kuavo_common/cmake'
        composed.parent.mkdir(parents=True)
        composed.symlink_to(helper.parent, target_is_directory=True)
        self.assertEqual(check(composed / helper.name), '/opt/ros/noetic')

import json
from pathlib import Path
import tempfile
import unittest
from robot_competition.common.diagnostics import source_revision


class ReleaseProvenance(unittest.TestCase):
    def test_archive_and_debian_revision_without_git(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.assertEqual(source_revision(root), "unknown")
            manifest = root / "installed/4pro/release.json"
            manifest.parent.mkdir(parents=True)
            manifest.write_text(json.dumps({"revision": "bundle-source"}))
            self.assertEqual(source_revision(root), "bundle-source")
            version = root / ".version/GIT_COMMIT"
            version.parent.mkdir()
            version.write_text("debian-source\n")
            self.assertEqual(source_revision(root), "debian-source")

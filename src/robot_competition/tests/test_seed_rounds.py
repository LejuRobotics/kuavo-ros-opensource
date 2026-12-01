"""Seed scheduling and persistent BAG/seed mapping (no ROS master needed)."""
import contextlib
from concurrent.futures import ThreadPoolExecutor
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, MagicMock, patch

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from robot_competition.cli import parse_args
from robot_competition.common.seeds import MAX_SEED, seed_for_round
from robot_competition.common.collection import Recorder, collect_rounds, read_bag_seeds, prepare_bag_seeds
from robot_competition.common import runner


class Seeds(unittest.TestCase):
    def test_order_defaults_extension_and_bounds(self):
        self.assertEqual([seed_for_round(None, i) for i in range(3)], [47, 48, 49])
        self.assertEqual([seed_for_round([10, 30, 5], i) for i in range(5)], [10, 30, 5, 6, 7])
        self.assertEqual([seed_for_round([0, 0, 2], i) for i in range(2)], [0, 0])
        self.assertEqual(seed_for_round([MAX_SEED], 0), MAX_SEED)
        with self.assertRaises(ValueError):
            seed_for_round([MAX_SEED], 1)

    def test_cli_counts_and_seed_lists(self):
        for mode in ("action", "collect", "eval"):
            args = parse_args(["task", "1", "--" + mode, "5", "--seed", "10", "30", "5"])
            self.assertEqual((args.mode, args.rounds, args.seed), (mode, 5, [10, 30, 5]))
        for argv in (["task", "1"], ["task", "1", "--eval"]):
            args = parse_args(argv)
            self.assertEqual((args.rounds, args.seed), (None, [47]))
        for mode in ("action", "collect"):
            self.assertEqual(parse_args(["task", "1", "--" + mode]).rounds, 1)
        with patch("sys.stdin.isatty", return_value=True), patch("builtins.input", return_value="1"), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(parse_args(["task", "--seed", "42"]).seed, [42])
        bad = [
            ["--action", "0"], ["--eval", "0"], ["--eval", "-1"],
            ["--seed"], ["--seed", "-1"], ["--seed", str(MAX_SEED + 1)], ["--seed", "abc"],
            ["--action", "--eval"], ["--eval", "--collect"],
            ["--eval", "--action"], ["--action", "--real"],
            ["--action", "2", "--seed", str(MAX_SEED)]]
        for suffix in bad:
            with self.subTest(suffix=suffix), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse_args(["task", "1"] + suffix)

    def test_action_runs_all_rounds_even_after_task_failure(self):
        seeds = []
        def action(task, seed, store, mode, task_id, root, log):
            seeds.append(seed)
            return seed != 30
        with tempfile.TemporaryDirectory() as temporary, contextlib.ExitStack() as stack:
            master = Mock()
            master.ModelMaster.return_value = contextlib.nullcontext()
            stack.enter_context(patch.dict(sys.modules, {
                "rospy": MagicMock(), "robot_competition.common.model_master": master}))
            stack.enter_context(patch.object(runner, "OUTPUTS", Path(temporary)))
            stack.enter_context(patch.object(runner, "load_task", return_value=Mock()))
            stack.enter_context(patch.object(runner, "Session", return_value=contextlib.nullcontext()))
            stack.enter_context(patch.object(runner, "ShutdownGuard", return_value=contextlib.nullcontext()))
            stack.enter_context(patch.object(runner, "action_round", side_effect=action))
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            code = runner.main(parse_args(["task", "1", "--action", "5", "--seed", "10", "30", "5"]))
        self.assertEqual(code, 1)
        self.assertEqual(seeds, [10, 30, 5, 6, 7])

    def test_real_uses_attempt_seeds_not_success_indices(self):
        used = []
        def attempt(number):
            seed = seed_for_round([10, 30], number - 1)
            used.append(seed)
            return seed != 30
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(collect_rounds(3, True, attempt), (4, 3))
        self.assertEqual(used, [10, 30, 31, 32])

    def test_host_forwards_every_mode(self):
        import importlib.util
        spec = importlib.util.spec_from_file_location("seed_host", PACKAGE / "scripts/host.py")
        host = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(host)
        for mode in ("action", "collect", "eval"):
            args = parse_args(["task", "1", "--" + mode, "3", "--seed", "30", "10", "--headless"])
            forwarded = parse_args(host.runtime_args(args))
            self.assertEqual((forwarded.mode, forwarded.rounds, forwarded.seed, forwarded.headless),
                             (mode, 3, [30, 10], True))
        forwarded = parse_args(host.runtime_args(parse_args(["task", "1"])))
        self.assertEqual((forwarded.mode, forwarded.rounds, forwarded.seed), ("eval", None, [47]))


class BagSeeds(unittest.TestCase):
    def recorder(self, root, task, seed):
        recorder = Recorder(root, task, ["/test"], None, None, seed=seed)
        recorder.process = Mock()
        recorder.process.poll.return_value = None
        recorder.process.wait.return_value = 0
        recorder.temporary.write_bytes(b"test bag")
        return recorder

    def setUp(self):
        self.rosbag = MagicMock()
        self.rosbag.Bag.return_value.__enter__.return_value.get_message_count.return_value = 1
        self.modules = patch.dict(sys.modules, {"rosbag": self.rosbag})
        self.modules.start()
        self.addCleanup(self.modules.stop)

    def test_disk_without_hardlinks_saves_and_never_overwrites(self):
        import errno
        for code in (errno.ENOSYS, errno.EOPNOTSUPP):
            with self.subTest(code=code), tempfile.TemporaryDirectory() as root:
                recorder = self.recorder(root, 1, 47)
                def unsupported(source, destination):
                    if Path(destination).name == "task1_001.bag":
                        Path(destination).write_bytes(b"other writer")
                    raise OSError(code, "hardlinks unsupported")
                with patch("robot_competition.common.collection.os.link", side_effect=unsupported):
                    self.assertTrue(recorder.finish(True))
                self.assertEqual(recorder.final.name, "task1_002.bag")
                self.assertEqual(recorder.final.read_bytes(), b"test bag")
                self.assertEqual((recorder.directory / "task1_001.bag").read_bytes(), b"other writer")
                self.assertEqual(read_bag_seeds(recorder.directory), {"task1_002.bag": 47})

    def test_failed_fallback_copy_leaves_no_committed_bag(self):
        import errno
        with tempfile.TemporaryDirectory() as root:
            recorder = self.recorder(root, 1, 47)
            with patch("robot_competition.common.collection.os.link",
                       side_effect=OSError(errno.ENOSYS, "unsupported")), \
                 patch("robot_competition.common.collection.shutil.copyfileobj",
                       side_effect=OSError(errno.ENOSPC, "disk full")):
                with self.assertRaises(OSError):
                    recorder.finish(True)
            self.assertFalse(recorder.saved)
            self.assertFalse(recorder.final.exists())
            self.assertTrue(recorder.temporary.exists())
            self.assertEqual(read_bag_seeds(recorder.directory), {})

    def test_mapping_append_failure_and_tasks(self):
        with tempfile.TemporaryDirectory() as root:
            for task, seed, success in ((1, 47, True), (1, 48, False), (1, 49, True), (2, 80, True)):
                recorder = self.recorder(root, task, seed)
                self.assertEqual(recorder.finish(success), success)
                recorder.process.poll.return_value = 0
                recorder.__exit__()
            self.assertEqual(read_bag_seeds(Path(root) / "task1"), {
                "task1_001.bag": 47, "task1_002.bag": 49})
            self.assertEqual(read_bag_seeds(Path(root) / "task2"), {"task2_001.bag": 80})
            self.assertFalse((Path(root) / "bag_seeds.json").exists())

    def test_corrupt_mapping_and_write_failure_preserve_old_files(self):
        with tempfile.TemporaryDirectory() as root:
            first = self.recorder(root, 1, 47)
            first.finish(True)
            manifest = Path(root) / "task1/bag_seeds.json"
            original = manifest.read_text()
            recorder = self.recorder(root, 1, 48)
            manifest.write_text("{bad")
            with self.assertRaises(ValueError):
                recorder.finish(True)
            self.assertEqual(manifest.read_text(), "{bad")
            manifest.write_text(original)
            with patch("robot_competition.common.collection.atomic_write", side_effect=OSError("disk full")):
                with self.assertRaises(OSError):
                    recorder.finish(True)
            self.assertFalse(recorder.saved)
            self.assertEqual(manifest.read_text(), original)
            self.assertEqual(list((Path(root) / "task1").glob("task1_*.bag")), [first.final])
            self.assertTrue(recorder.finish(True))
            self.assertEqual(recorder.final.name, "task1_002.bag")

    def test_interrupt_after_manifest_commit_keeps_complete_pair(self):
        from robot_competition.common.collection import atomic_write
        def commit_then_interrupt(path, text):
            atomic_write(path, text)
            raise KeyboardInterrupt()
        with tempfile.TemporaryDirectory() as root:
            recorder = self.recorder(root, 1, 47)
            with patch("robot_competition.common.collection.atomic_write", side_effect=commit_then_interrupt):
                with self.assertRaises(KeyboardInterrupt):
                    recorder.finish(True)
            recorder.process.poll.return_value = 0
            recorder.__exit__()
            self.assertTrue(recorder.saved)
            self.assertTrue(recorder.final.exists())
            self.assertEqual(read_bag_seeds(Path(root) / "task1"), {"task1_001.bag": 47})

    def test_legacy_migration_merges_tasks_and_preserves_numbering(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / "custom collect path"
            root.mkdir()
            legacy = root / "bag_seeds.json"
            old = {"task1/task1_001.bag": 47, "task1/task1_004.bag": 50,
                   "task2/task2_001.bag": 80}
            legacy.write_text(json.dumps(old))
            (root / "task1").mkdir()
            bag = root / "task1/task1_001.bag"
            bag.write_bytes(b"existing bag")
            (root / "task1/bag_seeds.json").write_text(json.dumps({"task1_002.bag": 48}))
            prepare_bag_seeds(root, 1)
            self.assertFalse(legacy.exists())
            self.assertEqual(json.loads((root / "bag_seeds.json.bak").read_text()), old)
            self.assertEqual(read_bag_seeds(root / "task1"), {
                "task1_001.bag": 47, "task1_002.bag": 48, "task1_004.bag": 50})
            self.assertEqual(read_bag_seeds(root / "task2"), {"task2_001.bag": 80})
            self.assertEqual(bag.read_bytes(), b"existing bag")
            prepare_bag_seeds(root, 1)  # Already migrated; safe to run again.
            recorder = self.recorder(root, 1, 51)
            recorder.finish(True)
            self.assertEqual(recorder.final.name, "task1_005.bag")
            self.assertEqual(read_bag_seeds(root / "task1")["task1_005.bag"], 51)
            self.assertFalse((root / "task3").exists())

    def test_migration_conflicts_and_bad_paths_leave_originals_untouched(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            legacy = root / "bag_seeds.json"
            (root / "task2").mkdir()
            target = root / "task2/bag_seeds.json"
            target.write_text('{"task2_001.bag": 99}')
            original = target.read_text()
            for mapping in (
                {"task1/task1_001.bag": 47, "task2/task2_001.bag": 80},
                {"../outside.bag": 47},
                {"task1/../../outside.bag": 47},
            ):
                with self.subTest(mapping=mapping):
                    legacy.write_text(json.dumps(mapping))
                    with self.assertRaises(ValueError):
                        prepare_bag_seeds(root, 1)
                    self.assertEqual(json.loads(legacy.read_text()), mapping)
                    self.assertEqual(target.read_text(), original)
                    self.assertFalse((root / "task1/bag_seeds.json").exists())
                    self.assertFalse((root / "bag_seeds.json.bak").exists())
            legacy.write_text('{"task1/task1_001.bag": 47}')
            backup = root / "bag_seeds.json.bak"
            backup.write_text("previous backup")
            with self.assertRaises(ValueError):
                prepare_bag_seeds(root, 1)
            self.assertEqual(backup.read_text(), "previous backup")
            self.assertTrue(legacy.exists())

    def test_partial_migration_can_retry_without_losing_records(self):
        from robot_competition.common.collection import atomic_write
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            legacy = root / "bag_seeds.json"
            original = '{"task1/task1_001.bag": 47, "task2/task2_001.bag": 80}'
            legacy.write_text(original)
            def write(path, text):
                if path.parent.name == "task2":
                    raise OSError("disk full")
                atomic_write(path, text)
            with patch("robot_competition.common.collection.atomic_write", side_effect=write):
                with self.assertRaises(OSError):
                    prepare_bag_seeds(root, 1)
            self.assertEqual(legacy.read_text(), original)
            self.assertFalse((root / "bag_seeds.json.bak").exists())
            prepare_bag_seeds(root, 2)
            self.assertEqual(read_bag_seeds(root / "task1"), {"task1_001.bag": 47})
            self.assertEqual(read_bag_seeds(root / "task2"), {"task2_001.bag": 80})
            self.assertEqual((root / "bag_seeds.json.bak").read_text(), original)

    def test_concurrent_writers_keep_every_mapping(self):
        with tempfile.TemporaryDirectory() as root:
            def save(seed):
                recorder = self.recorder(root, 1 if seed % 2 else 2, seed)
                recorder.finish(True)
                return recorder.final.relative_to(root).as_posix(), seed
            with ThreadPoolExecutor(max_workers=4) as pool:
                pairs = list(pool.map(save, range(47, 55)))
            mapping = {task + "/" + name: seed for task in ("task1", "task2")
                       for name, seed in read_bag_seeds(Path(root) / task).items()}
            self.assertEqual(mapping, dict(pairs))
            self.assertEqual(len(pairs), len(set(key for key, _ in pairs)))


if __name__ == "__main__":
    unittest.main()

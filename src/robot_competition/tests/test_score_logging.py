"""Score output must agree with files and survive all shared runner exit paths."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, MagicMock, patch

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'python'))
from robot_competition.cli import parse_args
from robot_competition.common.score_store import ScoreStore
from robot_competition.common import runner, evaluation


def score(edge=0, bin=0, bonus=0, done=False, success=False):
    return dict(total=edge+bin+bonus, components=dict(edge=edge, bin=bin, bonus=bonus),
                done=done, success=success)


class ScoreLogging(unittest.TestCase):
    def test_events_averages_and_files_in_every_mode(self):
        for mode in ('action', 'collect', 'eval'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as root:
                output = io.StringIO()
                with contextlib.redirect_stdout(output):
                    store = ScoreStore(root, mode, 1)
                    store.prepare(47)
                    store.start()
                    store.update(score())
                    self.assertEqual(output.getvalue(), '')
                    store.update(score(edge=20))
                    first = output.getvalue()
                    self.assertIn('到达边沿 +20 | 本轮累计：20 | 已结算平均分：0.00（0轮）', first)
                    for _ in range(3):
                        store.update(score(edge=20))
                    self.assertEqual(output.getvalue(), first)
                    store.update(score(edge=60, bin=20))
                    final = score(60, 30, 10, done=True, success=True)
                    store.update(final)
                    self.assertIn('进入收纳箱 +10、全部完成奖励 +10 | 本轮累计：100', output.getvalue())
                    event_count = output.getvalue().count('得分：')
                    store.complete(final, 'success')
                    self.assertEqual(output.getvalue().count('得分：'), event_count)
                    self.assertIn('本轮结束：100分 | 已结算平均分：100.00（1轮）', output.getvalue())
                    store.prepare(48)
                    store.start()
                    store.update(score(edge=20))
                    self.assertIn('本轮累计：20 | 已结算平均分：100.00（1轮）', output.getvalue())
                    store.complete(score(edge=40, bin=20, done=True), 'timeout')
                    store.prepare(49)
                    store.start()
                    store.update(score(edge=20))
                    store.invalidate('interrupted')
                    store.print_summary()
                text = output.getvalue()
                self.assertEqual(text.count('本轮结束：'), 2)
                self.assertEqual(text.count('本次运行结束'), 1)
                self.assertIn('有效结算：2轮 | 总得分：160 | 最终平均分：80.00', text)
                current = json.loads((store.directory/'score.json').read_text())
                average = json.loads((store.directory/'average.json').read_text())
                self.assertEqual((current['total'], current['status']), (20, 'invalid'))
                self.assertEqual((store.directory/'score.txt').read_text(), '20\n')
                self.assertEqual((average['valid_rounds'], average['score_sum'], average['average']), (2, 160, 80))
                self.assertEqual((store.directory/'average.txt').read_text(), '80.00\n')
                self.assertEqual([r['seed'] for r in average['rounds']], [47, 48])

    def test_file_failure_does_not_announce_unwritten_score_and_output_flushes(self):
        with tempfile.TemporaryDirectory() as root:
            store = ScoreStore(root, 'action', 1)
            store.prepare(47)
            store.start()
            with patch('builtins.print') as printed:
                with patch.object(store, 'write', side_effect=OSError('disk full')):
                    with self.assertRaises(OSError):
                        store.update(score(edge=20))
                printed.assert_not_called()
                store.prepare(48)
                store.start()
                store.complete(score(), 'timeout')
                store.print_summary()
                self.assertEqual(printed.call_count, 2)
                self.assertTrue(all(call.kwargs.get('flush') for call in printed.call_args_list))

    def test_shared_runner_summary_once_on_normal_and_interrupted_exit(self):
        for mode in ('action', 'collect', 'eval'):
            for interrupted in (False, True):
                with self.subTest(mode=mode, interrupted=interrupted), tempfile.TemporaryDirectory() as root, contextlib.ExitStack() as stack:
                    master = Mock()
                    master.ModelMaster.return_value = contextlib.nullcontext()
                    stack.enter_context(patch.dict(sys.modules, {'rospy': MagicMock(), 'robot_competition.common.model_master': master}))
                    stack.enter_context(patch.object(runner, 'OUTPUTS', Path(root)))
                    stack.enter_context(patch.object(runner, 'load_task', return_value=Mock()))
                    stack.enter_context(patch.object(runner, 'Session', return_value=contextlib.nullcontext()))
                    stack.enter_context(patch.object(runner, 'ShutdownGuard', return_value=contextlib.nullcontext()))
                    stack.enter_context(patch.dict('os.environ', {'COMPETITION_COLLECT_ROOT': str(Path(root)/'bags')}))
                    output = stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
                    def run_round(store, seed):
                        store.prepare(seed)
                        store.start()
                        store.complete(score(60, 30, 10, done=True, success=True), 'success')
                        if interrupted:
                            store.prepare(seed+1)
                            store.start()
                            store.update(score(edge=20))
                            store.invalidate('interrupted')
                            raise KeyboardInterrupt()
                        self.assertNotIn('本次运行结束', output.getvalue())
                        return True
                    stack.enter_context(patch.object(runner, 'action_round', side_effect=lambda task, seed, store, *args: run_round(store, seed)))
                    stack.enter_context(patch.object(evaluation, 'evaluate',
                        side_effect=lambda task, task_id, store, log, seeds, count: run_round(store, seeds[0])))
                    args = parse_args(['task', '1', '--'+mode, '--headless'])
                    if interrupted:
                        with self.assertRaises(KeyboardInterrupt):
                            runner.main(args)
                    else:
                        runner.main(args)
                    self.assertEqual(output.getvalue().count('本次运行结束'), 1)
                    self.assertIn('有效结算：1轮 | 总得分：100 | 最终平均分：100.00', output.getvalue())


if __name__ == '__main__':
    unittest.main()

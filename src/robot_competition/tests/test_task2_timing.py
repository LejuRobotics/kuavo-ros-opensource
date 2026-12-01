"""Task2 deadlines and eval penalty use elapsed wall time since accepted start."""
import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import mujoco
from robot_competition.tasks.food_boxes import Scene,LIMIT,EVAL_LIMIT
from robot_competition.tasks.conveyor import LIMIT as TASK1_LIMIT
from robot_competition.common.score_store import ScoreStore

class Task2Timing(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene=Scene(47)

    def setUp(self):
        s=self.scene
        mujoco.mj_resetData(s.model,s.data)
        mujoco.mj_forward(s.model,s.data)
        s.lifted.clear();s.above_sources.clear();s.nest_count=0
        s.elapsed=0.;s.task_started_at=s.finished_elapsed=None
        s.running=True;s.success=s.done=False
        s.finish_standard_action=s.action_finished=False
        s.time_limit=LIMIT

    def nest(self):
        s=self.scene
        for i,q in enumerate(s.box_q):
            s.data.qpos[q:q+3]=[.4,-.3,.8+.04*i]
        mujoco.mj_forward(s.model,s.data)
        s.update_score()

    def test_task_specific_limits(self):
        self.assertEqual(LIMIT,35)
        self.assertEqual(EVAL_LIMIT,45)
        self.assertEqual(TASK1_LIMIT,45)

    def test_late_nesting_cannot_turn_timeout_into_success(self):
        s=self.scene;s.elapsed=35.
        self.nest()
        self.assertTrue(s.done)
        self.assertFalse(s.success)
        self.assertEqual(s.result()["total"],0)
        s.elapsed=36.
        self.nest()
        self.assertFalse(s.success)

    def test_nesting_before_deadline_remains_success(self):
        s=self.scene;s.elapsed=34.99
        self.nest()
        self.assertTrue(s.success)
        self.assertEqual(s.result()["components"]["bonus"],10)

    def test_eval_whole_seconds_cap_floor_and_no_timeout(self):
        s=self.scene;s.time_limit=None
        s.lifted.update([0,1]);s.above_sources.update([0,1]);s.nest_count=2
        for elapsed,penalty in [(35.8,0),(44.99,0),(45.,0),(45.8,0),(46.,1),(64.99,19),(65.,20),(90.,20)]:
            s.elapsed=elapsed
            r=s.result()
            self.assertEqual(r["components"]["time_penalty"],-penalty)
            self.assertEqual(r["total"],90-penalty)
            self.assertFalse(r["done"])
        s.lifted.clear();s.above_sources.clear();s.nest_count=0
        self.assertEqual(s.result()["total"],0)

    def test_elapsed_uses_monotonic_wall_clock_and_freezes_at_finish(self):
        s=self.scene;s.time_limit=None;s.task_started_at=100.
        s.elapsed=1.  # Slow physics must not delay the time penalty.
        with patch("robot_competition.tasks.food_boxes.time.monotonic",return_value=146.8):
            self.nest()
            before=s.result()
            self.assertEqual(before["components"]["time_penalty"],-1)
            self.assertTrue(before["success"])
        with patch("robot_competition.tasks.food_boxes.time.monotonic",return_value=200.):
            self.assertEqual(s.result(),before)

    def test_wall_deadline_applies_even_when_physics_is_slow(self):
        s=self.scene;s.task_started_at=100.;s.elapsed=1.
        with patch("robot_competition.tasks.food_boxes.time.monotonic",return_value=135.):
            self.nest()
        self.assertTrue(s.done)
        self.assertFalse(s.success)

    def test_negative_score_changes_are_logged_and_averaged(self):
        with tempfile.TemporaryDirectory() as root, contextlib.redirect_stdout(io.StringIO()) as log:
            store=ScoreStore(root,"eval",2);store.prepare(47);store.start()
            store.update(dict(total=50,components=dict(nest=40,bonus=10,time_penalty=0),done=False,success=False))
            result=dict(total=49,components=dict(nest=40,bonus=10,time_penalty=-1),done=True,success=True)
            store.complete(result,"success")
            self.assertIn("超时扣分 -1",log.getvalue())
            self.assertEqual(json.loads((Path(root)/"eval/task2/score.json").read_text())["total"],49)
            self.assertEqual(json.loads((Path(root)/"eval/task2/average.json").read_text())["average"],49)

"""Fixed current score and session average, adapted from openlet ModelScoreStore."""
import json
import math
import os
import sys
from pathlib import Path
import tempfile
from datetime import datetime, timezone

from .errors import ScoreWriteError


def atomic_write(path, text):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=".score-", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w") as stream:
            os.fchmod(stream.fileno(), 0o644)
            stream.write(text)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, str(path))
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def timestamp():
    return datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")


def print_score(message, color):
    if sys.stdout.isatty():
        message = "\033[1;{}m{}\033[0m".format(color, message)
    print(message, flush=True)


class ScoreStore:
    def __init__(self, root, mode, task_id):
        self.directory = Path(root) / mode / ("task" + str(task_id))
        self.session_id = timestamp() + "_pid" + str(os.getpid())
        self.base = dict(mode=mode, task_id=task_id, session_id=self.session_id)
        self.round = 0
        self.pending_seed = None
        self.records = []
        self.current = dict(self.base, round=0, seed=None, status="preparing",
                            total=0, components={}, success=False)
        self.write()
        self.write_average()

    def _write_file(self, path, text):
        try:
            atomic_write(path, text)
        except OSError as error:
            if self.base["mode"] == "eval":
                raise ScoreWriteError("成绩保存失败 {}: {}".format(path, error)) from error
            raise

    def preparation_failed(self, seed, attempt, reason):
        # Preserve the last scored round and average; this is not a new start.
        self.current["preparation_failure"] = dict(
            seed=seed, attempt=attempt, status="invalid", reason=str(reason))
        self.write()

    def write(self):
        self.current["updated_at"] = datetime.now(timezone.utc).isoformat()
        # JSON is authoritative; each file replacement is individually atomic.
        self._write_file(self.directory / "score.json",
                     json.dumps(self.current, ensure_ascii=False, indent=2) + "\n")
        self._write_file(self.directory / "score.txt", str(self.current["total"]) + "\n")

    def prepare(self, seed):
        # Reset prepares a scene, not a scored round. Preserve the last result.
        self.pending_seed = seed
        if self.round == 0:
            self.current.update(seed=seed, status="preparing")
            self.write()

    def start(self):
        if self.pending_seed is None:
            raise ValueError("no prepared scene to start")
        previous = self.current
        self.current = dict(self.base, round=self.round + 1, seed=self.pending_seed,
                            status="running", total=0, components={}, success=False)
        try:
            self.write()
        except BaseException:
            self.current = previous
            raise
        self.round += 1
        self.pending_seed = None

    def update(self, result, status="running"):
        if self.pending_seed is not None or self.current["status"] != "running":
            raise ValueError("round has already been finalized")
        total = result["total"]
        if isinstance(total, bool) or not isinstance(total, (int, float)) or not math.isfinite(total):
            raise ValueError("score total must be a finite number")
        if not isinstance(result["components"], dict):
            raise ValueError("score components must be a dictionary")
        if type(result["success"]) is not bool or type(result["done"]) is not bool:
            raise ValueError("done and success must be booleans")
        previous_total = self.current["total"]
        previous_components = self.current["components"]
        self.current.update(total=total, components=dict(result["components"]),
                            success=result["success"], status=status)
        self.write()
        if total != previous_total or self.current["components"] != previous_components:
            labels = {"edge": "到达边沿", "bin": "进入收纳箱", "bonus": "全部完成奖励",
                      "lift": "抓起食品盒", "above": "到达食品盒上方", "nest": "完成收纳", "time_penalty": "超时扣分",
                      "left_lift": "左手提起", "scan": "扫码", "right_lift": "右手提起", "sort": "正确分拣"}
            additions = []
            for key, value in self.current["components"].items():
                previous = previous_components.get(key, 0)
                if isinstance(value, (int, float)) and isinstance(previous, (int, float)) and value != previous:
                    additions.append("{} {:+g}".format(labels.get(key, key), value - previous))
            if additions or total != previous_total:
                detail = "、".join(additions) or "总分 {:+g}".format(total - previous_total)
                label = "得分变化" if any(value < previous_components.get(key, 0)
                    for key,value in self.current["components"].items()
                    if isinstance(value,(int,float)) and isinstance(previous_components.get(key,0),(int,float))) else "得分"
                self.log_score("{}：{} | 本轮累计：{:g}".format(label, detail, total))

    def complete(self, result, reason):
        if result["success"] and not result["done"]:
            raise ValueError("an unfinished round cannot succeed")
        self.current["finish_reason"] = reason
        self.update(result, "completed")
        self.records.append(dict(self.current))
        self.write_average()
        self.log_score("本轮结束：{:g}分".format(self.current["total"]), color=92)

    def invalidate(self, reason):
        if self.pending_seed is not None or self.current["status"] != "running":
            return
        self.current.update(status="invalid", success=False, finish_reason=str(reason))
        self.write()

    def write_average(self):
        total = sum(record["total"] for record in self.records)
        average = total / len(self.records) if self.records else 0
        payload = dict(self.base, valid_rounds=len(self.records), score_sum=total,
                       average=average, rounds=self.records)
        self._write_file(self.directory / "average.json",
                     json.dumps(payload, ensure_ascii=False, indent=2) + "\n")
        self._write_file(self.directory / "average.txt", "{:.2f}\n".format(average))
        self.average = payload

    def log_score(self, message, color=93):
        print_score("[task{} {}][第{}轮 seed={}] {} | 已结算平均分：{:.2f}（{}轮）".format(
            self.base["task_id"], self.base["mode"], self.round, self.current["seed"],
            message, self.average["average"], self.average["valid_rounds"]), color)

    def print_summary(self):
        print_score("[task{} {}] 本次运行结束 | 有效结算：{}轮 | 总得分：{:g} | 最终平均分：{:.2f}".format(
            self.base["task_id"], self.base["mode"], self.average["valid_rounds"],
            self.average["score_sum"], self.average["average"]), 96)

"""One container-local owner; never kill processes by name."""
import fcntl
import json
import os
from pathlib import Path
import signal
import time

LOCK = Path("/tmp/robot_competition.lock")
STATE = Path("/tmp/robot_competition.json")


def birth(pid):
    try:
        raw = Path("/proc/{}/stat".format(pid)).read_text()
        return raw[raw.rindex(")") + 2:].split()[19]
    except (OSError, ValueError, IndexError):
        return None


def active():
    try:
        state = json.loads(STATE.read_text())
        return state if birth(state["pid"]) == state["birth"] else None
    except (OSError, ValueError, KeyError):
        return None


def status():
    state = active()
    print(json.dumps(state, ensure_ascii=False) if state else "无运行中的比赛会话")
    return state


def stop():
    state = active()
    if state is None:
        print("无运行中的比赛会话")
        return
    try:
        os.kill(state["pid"], signal.SIGTERM)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + 60
    while birth(state["pid"]) == state["birth"]:
        if time.monotonic() > deadline:
            raise RuntimeError("会话仍在清理，请查看日志；未强制终止录包进程")
        time.sleep(0.1)
    print("比赛会话已停止")


class Session:
    def __init__(self, mode, task_id):
        self.mode, self.task_id = mode, task_id

    def __enter__(self):
        self.handle = LOCK.open("a+")
        try:
            fcntl.flock(self.handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.handle.close()
            raise RuntimeError("已有比赛会话或构建任务运行中；请先查看 status")
        STATE.write_text(json.dumps(dict(pid=os.getpid(), birth=birth(os.getpid()),
                                        mode=self.mode, task_id=self.task_id)))
        return self

    def __exit__(self, *exc):
        try:
            STATE.unlink()
        finally:
            self.handle.close()

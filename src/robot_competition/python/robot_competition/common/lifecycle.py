"""Owned process teardown adapted from openlet; no global process killing."""
import os
import signal
import time

def _ppid_of(pid):
    """Return the parent pid of ``pid``, or None if it cannot be read."""
    try:
        with open("/proc/{}/stat".format(pid), "rb") as stream:
            data = stream.read()
    except OSError:
        return None
    # comm can contain spaces and parentheses, so split after the *last* ')'.
    # What follows is "state ppid ...".
    try:
        fields = data[data.rindex(b")") + 2:].split()
        return int(fields[1])
    except (ValueError, IndexError):
        return None


def _protected_pids():
    """This process and its ancestors -- never signal these.

    Ancestors rather than the whole process group: a task script started
    without ``setsid`` shares this process group, and it is exactly the kind of
    orphan the sweep is meant to catch.
    """
    protected = set()
    pid = os.getpid()
    while pid and pid not in protected:
        protected.add(pid)
        pid = _ppid_of(pid)
    return protected


class ShutdownGuard(object):
    """Reap owned process trees on normal exit and on INT/TERM/HUP."""

    SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)

    def __init__(self, task_id, log=print):
        self.task_id = task_id
        self.log = log
        self._children = []
        self._process_groups = {}
        self._graceful = set()
        self._tracked = {}
        self._interrupts = 0
        self._cleaning = False
        self._swept = False
        self._previous_handlers = {}

    def __enter__(self):
        self._previous_handlers = {
            sig: signal.signal(sig, self._on_interrupt) for sig in self.SIGNALS}
        return self

    def __exit__(self, *_exc):
        try:
            self.sweep()
        finally:
            for sig, handler in self._previous_handlers.items():
                signal.signal(sig, handler)
        return False

    def _on_interrupt(self, signum, _frame):
        if self._cleaning or self._interrupts:
            self.log("[INFO] 正在清理本次资源，忽略重复退出信号。")
            return
        self._interrupts += 1
        self.log("[INFO] 收到退出信号 {}，开始清理。".format(signum))
        raise KeyboardInterrupt

    def add(self, process, graceful=False, process_group=False):
        if process is not None:
            if process_group:
                try:
                    pgid = os.getpgid(process.pid)
                except ProcessLookupError:
                    pgid = None
                if pgid == os.getpgrp():
                    raise ValueError(
                        "refusing to manage the supervisor's own process group")
                self._process_groups[process] = process.pid
            self._children.append(process)
            if graceful:
                self._graceful.add(process)
            self._swept = False
        return process

    @staticmethod
    def _process_snapshot():
        result = {}
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open("/proc/{}/stat".format(name), "rb") as stream:
                    raw = stream.read()
                fields = raw[raw.rindex(b")") + 2:].split()
                # State, PPID, PGID, start time; birth time prevents PID reuse.
                if fields[0] != b"Z":
                    result[int(name)] = (
                        int(fields[1]), int(fields[2]), int(fields[19]))
            except (OSError, ValueError, IndexError):
                pass
        return result

    def _alive_children(self):
        """Snapshot descendants before signalling parents, including setsid children."""
        snapshot = self._process_snapshot()
        protected = _protected_pids()
        owners = {
            pid: owner for pid, (birth, owner) in self._tracked.items()
            if pid in snapshot and snapshot[pid][2] == birth}
        groups = {pgid: process for process, pgid in self._process_groups.items()}
        for process in self._children:
            # poll() also reaps exited direct children.
            if process.poll() is None and process.pid in snapshot:
                owners[process.pid] = process
        for pid, (_, pgid, _) in snapshot.items():
            if pgid in groups and pid not in protected:
                owners.setdefault(pid, groups[pgid])
        while True:
            found = {pid: owners[ppid] for pid, (ppid, _, _) in snapshot.items()
                     if ppid in owners and pid not in owners and pid not in protected}
            if not found:
                break
            owners.update(found)
        for pid, owner in owners.items():
            self._tracked[pid] = (snapshot[pid][2], owner)
        return owners

    def _signal_children(self, signum, graceful_only=False, roots_only=False):
        for pid, owner in self._alive_children().items():
            if graceful_only and owner not in self._graceful:
                continue
            if roots_only and pid != owner.pid:
                continue
            # Check again immediately before signalling a saved PID.
            try:
                with open("/proc/{}/stat".format(pid), "rb") as stream:
                    raw = stream.read()
                birth = int(raw[raw.rindex(b")") + 2:].split()[19])
                if birth == self._tracked[pid][0]:
                    os.kill(pid, signum)
            except (OSError, ValueError, IndexError):
                pass

    def _wait_for_children(self, seconds, graceful_only=False):
        deadline = time.monotonic() + seconds
        while True:
            alive = self._alive_children()
            if graceful_only:
                alive = {pid: owner for pid, owner in alive.items()
                         if owner in self._graceful}
            if not alive or time.monotonic() >= deadline:
                return alive
            time.sleep(0.1)

    def sweep(self, grace=10.0):
        if self._swept:
            return
        if not self._children:
            self._swept = True
            return
        self._cleaning = True
        handlers = {sig: signal.signal(sig, self._on_interrupt) for sig in self.SIGNALS}
        try:
            self.log("[INFO] 清理本次资源：先完成录包，再关闭仿真与辅助进程。")
            self._alive_children()
            if self._graceful:
                self._signal_children(signal.SIGINT, graceful_only=True, roots_only=True)
                self._wait_for_children(grace, graceful_only=True)
            # Let roslaunch send ROS-aware shutdown signals and unregister
            # nodes before escalating to descendants that failed to follow it.
            self._signal_children(signal.SIGTERM, roots_only=True)
            remaining = self._wait_for_children(grace)
            if remaining:
                self._signal_children(signal.SIGTERM)
                remaining = self._wait_for_children(2.0)
            if remaining:
                self.log("[WARNING] 退出超时，强制回收本次进程：{}".format(sorted(remaining)))
                self._signal_children(signal.SIGKILL)
                remaining = self._wait_for_children(2.0)
            if remaining:
                raise RuntimeError("本次资源清理未完成，残留 PID：{}".format(sorted(remaining)))
            self._children.clear()
            self._process_groups.clear()
            self._graceful.clear()
            self._tracked.clear()
            self._swept = True
            self.log("[INFO] 本次资源清理完成：已核验进程树无运行残留。")
        finally:
            self._cleaning = False
            for sig, handler in handlers.items():
                signal.signal(sig, handler)

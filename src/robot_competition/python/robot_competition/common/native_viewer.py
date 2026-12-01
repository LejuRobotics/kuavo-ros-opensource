"""Owned native MuJoCo window; display snapshots never write back to physics."""
import os
from pathlib import Path
import queue
import subprocess
import sys
import tempfile
import threading
import time

SCRIPT = Path(__file__).resolve().parents[3] / "scripts/native_viewer.py"


class NativeViewer:
    def __init__(self, xml, data, guard):
        self.frames = queue.Queue(maxsize=1)
        self.ready = threading.Event()
        self.user_closed = threading.Event()
        self.closing = threading.Event()
        self.error = None
        self.process = None
        self.threads = []
        self.directory = tempfile.TemporaryDirectory(prefix="competition-viewer-")
        try:
            model = Path(self.directory.name) / "scene.xml"
            model.write_text(xml)
            # GLFW belongs to this fresh process; camera EGL stays in the parent.
            env = dict(os.environ, MUJOCO_GL="glfw")
            self.process = guard.add(subprocess.Popen(
                [sys.executable, str(SCRIPT), str(model)], env=env,
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                bufsize=1, start_new_session=True), process_group=True)
            for function in (self.write_frames, self.read_events):
                thread = threading.Thread(target=function, daemon=True)
                self.threads.append(thread)
                thread.start()
            self.offer(data)
            deadline = time.monotonic() + 15
            while not self.ready.wait(.05):
                self.check()
                if time.monotonic() > deadline:
                    raise RuntimeError("MuJoCo 原生窗口启动超时，请检查 DISPLAY/X11")
        except BaseException:
            self.close()
            raise

    def offer(self, data):
        if self.closing.is_set():
            return
        frame = {name: getattr(data, name).tolist()
                 for name in ("qpos", "qvel", "act", "ctrl", "mocap_pos", "mocap_quat")}
        frame["time"] = float(data.time)
        # A slow/minimized window must not accumulate frames or block physics.
        try:
            self.frames.put_nowait(frame)
        except queue.Full:
            try:
                self.frames.get_nowait()
            except queue.Empty:
                pass
            self.frames.put_nowait(frame)

    def write_frames(self):
        import json
        try:
            while not self.closing.is_set():
                try:
                    frame = self.frames.get(timeout=.1)
                except queue.Empty:
                    continue
                self.process.stdin.write(json.dumps(frame, separators=(",", ":")) + "\n")
                self.process.stdin.flush()
        except (OSError, ValueError):
            # CLOSED/ERROR or the process exit supplies the authoritative reason.
            pass

    def read_events(self):
        for line in self.process.stdout:
            event = line.strip()
            if event == "READY":
                self.ready.set()
            elif event == "CLOSED":
                self.user_closed.set()
            elif event.startswith("ERROR "):
                self.error = event[6:]

    def check(self):
        # Closing the window interrupts the entire collection session, not one retry.
        if self.user_closed.is_set():
            raise KeyboardInterrupt("用户关闭 MuJoCo 窗口")
        if self.error:
            raise RuntimeError(self.error)
        if self.process is not None and self.process.poll() is not None:
            # Give the stdout reader the final CLOSED event before classifying EOF.
            for thread in self.threads[1:]:
                thread.join(timeout=.2)
            if self.user_closed.is_set():
                raise KeyboardInterrupt("用户关闭 MuJoCo 窗口")
            raise RuntimeError("MuJoCo 原生窗口异常退出: {}".format(self.process.returncode))

    def close(self):
        self.closing.set()
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=3)
            for thread in self.threads:
                thread.join(timeout=2)
            for stream in (self.process.stdin, self.process.stdout):
                try:
                    stream.close()
                except OSError:
                    pass  # A user-closed window can leave a buffered broken pipe.
        self.directory.cleanup()

#!/usr/bin/env python3
"""Native GLFW viewer of a private model/data copy. No physics or ROS commands."""
import json
import signal
import sys
import threading

import mujoco
import mujoco.viewer
import numpy as np


def main():
    stop = threading.Event()
    available = threading.Event()
    lock = threading.Lock()
    latest = [None]
    error = [None]

    def read_frames():
        try:
            for line in sys.stdin:
                frame = json.loads(line)
                with lock:
                    latest[0] = frame
                available.set()
                if stop.is_set():
                    break
        except Exception as exception:
            error[0] = exception
        finally:
            stop.set()

    def apply(frame, data):
        for name in ("qpos", "qvel", "act", "ctrl", "mocap_pos", "mocap_quat"):
            target = getattr(data, name)
            target[:] = np.asarray(frame[name]).reshape(target.shape)
        data.time = frame["time"]

    for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(signum, lambda *_: stop.set())
    model = mujoco.MjModel.from_xml_path(sys.argv[1])
    data = mujoco.MjData(model)
    threading.Thread(target=read_frames, daemon=True).start()
    if not available.wait(10) or stop.is_set():
        raise RuntimeError("未收到仿真初始状态")
    with lock:
        apply(latest[0], data)
    mujoco.mj_forward(model, data)
    # Native rendering controls are available; actuator/joint editing panel is hidden.
    with mujoco.viewer.launch_passive(model, data, show_left_ui=True, show_right_ui=False) as viewer:
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            viewer.cam.lookat[:] = [.25, -.10, .90]
            viewer.cam.distance = 3.2
            viewer.cam.azimuth = 130
            viewer.cam.elevation = -12
        print("READY", flush=True)
        while not stop.is_set():
            if not viewer.is_running():
                print("CLOSED", flush=True)
                return
            with lock:
                frame = latest[0]
            with viewer.lock():
                apply(frame, data)
                mujoco.mj_forward(model, data)
                viewer.perturb.active = 0
                viewer.perturb.active2 = 0
            viewer.sync()
            stop.wait(1 / 30)
        if error[0] is not None:
            raise error[0]


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print("ERROR " + str(error), flush=True)
        raise

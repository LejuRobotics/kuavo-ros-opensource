#!/usr/bin/env python3
"""Host-side mutual exclusion for the 5W and 4Pro simulation entry points."""
import fcntl
import os
from pathlib import Path
import re
import subprocess
import sys

ACTIVE = re.compile(r"(?:^|[ /])(?:helperfunc|model_entry)\.py(?:\s|$)|"
                    r"competition_entry\.py\s+task(?:\s|$)|"
                    r"roslaunch\s+(?:data_challenge_simulator|[^ ]*biped_control\.launch)|"
                    r"__name:=(?:nodelet_mujoco|nodelet_controller|nodelet_manager|competition_controller_manager)(?:\s|$)")


def acquire():
    inherited = os.environ.get("KUAVO_SIM_LOCK_FD")
    if inherited:
        fd = int(inherited)
        if os.fstat(fd).st_ino != os.stat(lock_path()).st_ino:
            raise RuntimeError("Invalid inherited simulator lock")
        return fd
    fd = os.open(lock_path(), os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise RuntimeError("已有仿真入口正在运行或构建，请先停止后再切换 5W / 4Pro。")
    # Also detect a simulator started from an older checkout without this lock.
    try:
        result = subprocess.run(["docker", "ps", "--format", "{{.Names}}"],
                                capture_output=True, text=True, check=True)
        for name in result.stdout.splitlines():
            top = subprocess.run(["docker", "top", name, "-eo", "pid,args"],
                                 capture_output=True, text=True)
            if top.returncode:
                raise RuntimeError("无法核查容器运行状态：" + name)
            if any(ACTIVE.search(line) for line in top.stdout.splitlines()[1:]):
                raise RuntimeError("容器 " + name + " 中已有仿真运行；请使用对应入口 stop 后再切换。")
    except BaseException:
        os.close(fd)
        raise
    os.set_inheritable(fd, True)
    os.environ["KUAVO_SIM_LOCK_FD"] = str(fd)
    return fd


def lock_path():
    return "/tmp/kuavo-openlet-simulation-{}.lock".format(os.getuid())


if __name__ == "__main__":
    try:
        acquire()
        os.execvp(sys.argv[1], sys.argv[1:])
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        print("[ERROR] " + str(error), file=sys.stderr)
        sys.exit(1)

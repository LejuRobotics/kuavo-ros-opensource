#!/usr/bin/env python3
"""Host-only Docker launcher. All arguments use argv, never shell interpolation."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE / "python"))
from robot_competition.cli import parse_args
from robot_competition.tasks.registry import load_task

WORKSPACE = "/root/kuavo_ws"
COLLECT = "/competition_bags"
IMAGE = os.environ.get("COMPETITION_IMAGE", "kuavo_opensource_mpc_wbc_img:0.6.1-gpu")
CONTAINER = os.environ.get("COMPETITION_CONTAINER", "kuavo-robot-competition")
ENTRY = WORKSPACE + "/src/robot_competition/scripts/competition_entry.py"
ENV = "source /opt/ros/noetic/setup.bash; source /root/kuavo_ws/.competition/devel/setup.bash; export COMPETITION_SOURCE_ROOT=/root/kuavo_ws/.competition/src"


def git_metadata():
    if not (ROOT / ".git").is_file():
        return None
    value = subprocess.check_output(
        ["git", "-C", str(ROOT), "rev-parse", "--git-common-dir"], text=True).strip()
    return (ROOT / value).resolve()


def docker(*args, capture=False):
    return subprocess.run(["docker", *args], check=True, text=True,
        stdout=subprocess.PIPE if capture else None)


def inspect():
    result = subprocess.run(["docker", "inspect", CONTAINER], text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    return json.loads(result.stdout)[0] if result.returncode == 0 else None


def validate(info, collect=None):
    mounts = {item["Destination"]: Path(item["Source"]).resolve() for item in info["Mounts"]}
    metadata = git_metadata()
    if metadata is not None and (mounts.get(str(metadata)) != metadata or
                                 not any(item["Destination"] == str(metadata) and not item.get("RW", True)
                                         for item in info["Mounts"])):
        raise ValueError("worktree 容器缺少只读 Git 元数据挂载，请重新 setup 新容器")
    if mounts.get(WORKSPACE) != ROOT.resolve():
        raise ValueError("容器挂载的仓库不是当前目录；请使用其他 COMPETITION_CONTAINER")
    if info["Config"]["Image"] != IMAGE or info["HostConfig"]["NetworkMode"] != "host":
        raise ValueError("容器镜像或网络配置不符；请使用其他 COMPETITION_CONTAINER")
    if COLLECT not in mounts:
        raise ValueError("容器缺少 BAG 根目录挂载，请检查 setup 配置")
    if collect is not None and mounts[COLLECT] != collect:
        raise ValueError("已有采集挂载为 {}，请求为 {}；请使用其他 COMPETITION_CONTAINER，或停止后显式重建容器".format(mounts[COLLECT], collect))
    return mounts[COLLECT]


def ensure_running():
    info = inspect()
    if info is None:
        raise ValueError("容器不存在，请先执行 setup")
    validate(info)
    if not info["State"]["Running"]:
        docker("start", CONTAINER)


def setup(args):
    docker("info", capture=True)
    docker("image", "inspect", IMAGE, capture=True)
    collect = Path(args.mount_collect_path).expanduser().resolve() if args.mount_collect_path else PACKAGE / "outputs/bags"
    info = inspect()
    if info is not None:
        validate(info, collect)
    collect.mkdir(parents=True, exist_ok=True)
    if not collect.is_dir() or not os.access(str(collect), os.W_OK):
        raise ValueError("采集目录不可写: " + str(collect))
    if info is None:
        gpu = os.environ.get("COMPETITION_GPU", "1")
        if gpu not in ("0", "1"):
            raise ValueError("COMPETITION_GPU 必须为 0 或 1")
        argv = ["run", "-d", "--init", "--name", CONTAINER, "--network", "host",
                "--workdir", WORKSPACE, "-e", "QT_X11_NO_MITSHM=1",
                "--mount", "type=bind,src={},dst={}".format(ROOT, WORKSPACE),
                "--mount", "type=bind,src={},dst={}".format(collect, COLLECT)]
        if "," in str(ROOT) or "," in str(collect):
            raise ValueError("Docker 挂载路径不能包含逗号")
        metadata = git_metadata()
        if metadata is not None:
            argv += ["--mount", "type=bind,src={},dst={},readonly".format(metadata, metadata)]
        if gpu == "1":
            argv += ["--gpus", "all"]
        if Path("/tmp/.X11-unix").is_dir():
            argv += ["--mount", "type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix"]
        docker(*argv, IMAGE, "sleep", "infinity")
    ensure_running()
    docker("exec", CONTAINER, "bash", "-lc",
           "set -e; test -f /opt/drake/lib/libdrake.so; "
           "printf '%s\n' /opt/drake/lib > /etc/ld.so.conf.d/kuavo-drake.conf; ldconfig")
    docker("exec", CONTAINER, "python3", "-c",
           "import tempfile; f=tempfile.TemporaryFile(dir='/competition_bags'); f.close()")
    docker("exec", CONTAINER, "python3", "-m", "pip", "install",
           "--disable-pip-version-check", "-r",
           WORKSPACE + "/src/robot_competition/requirements-simulation.txt")
    print("容器: {}\n仓库: {}\nBAG 根目录: {}".format(CONTAINER, ROOT, collect))
    check_build()


def check_build(mode="check", jobs=8):
    info = inspect()
    if info is None:
        raise ValueError("容器不存在，请先执行 setup")
    # Same lock as task execution; never rebuild a running controller.
    docker("exec", CONTAINER, "flock", "-n", "/tmp/robot_competition.lock",
           "bash", "-lc", 'set -e; source /opt/ros/noetic/setup.bash; exec python3 "$@"',
           "bash", WORKSPACE + "/src/robot_competition/scripts/build_workspace.py",
           mode, info["Image"], "-j", str(jobs))


def build(args):
    ensure_running()
    check_build("build", args.j)


def runtime_args(args):
    result = ["task", str(args.task_id), "--" + args.mode]
    if args.rounds is not None:
        result += [str(args.rounds)]
    if args.real:
        result.append("--real")
    result += ["--seed", *map(str, args.seed)]
    if args.headless:
        result.append("--headless")
    return result


def run(args):
    # Reject missing tasks before touching Docker, scores, or runtime files.
    load_task(args.task_id)
    ensure_running()
    check_build()
    display = None if args.headless else (os.environ.get("DISPLAY") or ":0")
    extra = ["-e", "COMPETITION_COLLECT_ROOT=" + COLLECT]
    for name in ("COMPETITION_ROBOT_VERSION", "MUJOCO_GL"):
        if name in os.environ:
            extra += ["-e", name + "=" + os.environ[name]]
    if display:
        extra += ["-e", "DISPLAY=" + display]
        access = subprocess.run(["xhost", "+SI:localuser:root"], env=dict(os.environ, DISPLAY=display),
                                capture_output=True, text=True, timeout=5)
        if access.returncode:
            raise ValueError("无法访问图形桌面 {}，请设置 DISPLAY 或使用 --headless：{}".format(
                display, access.stderr.strip()))
        probe = subprocess.run(["docker", "exec", "-e", "DISPLAY=" + display, CONTAINER,
            "python3", "-c",
            "import ctypes; x=ctypes.CDLL('libX11.so.6'); x.XOpenDisplay.restype=ctypes.c_void_p; "
            "d=x.XOpenDisplay(None); "
            "x.XCloseDisplay.argtypes=[ctypes.c_void_p]; "
            "x.XCloseDisplay(d) if d else None; raise SystemExit(0 if d else 1)"],
            capture_output=True, text=True, timeout=10)
        if probe.returncode:
            raise ValueError("容器无法访问 X11，请检查 /tmp/.X11-unix 挂载或使用 --headless")
    argv = ["docker", "exec", "-it" if sys.stdin.isatty() and sys.stdout.isatty() else "-i",
            *extra, CONTAINER, "bash", "-lc", "set -e; " + ENV + '; exec python3 "$@"',
            "bash", ENTRY, *runtime_args(args)]
    process = subprocess.Popen(argv)
    def stop(_signum, _frame):
        subprocess.run(["docker", "exec", CONTAINER, "python3", ENTRY, "stop"], check=False)
    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        return process.wait()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def main():
    args = parse_args()
    if args.command == "setup":
        setup(args)
    elif args.command == "build":
        build(args)
    elif args.command in ("status", "stop"):
        info = inspect()
        if info is None:
            print("容器不存在")
            return 0
        validate(info)
        print("容器 {}: {}".format(CONTAINER, info["State"]["Status"]))
        if info["State"]["Running"]:
            docker("exec", CONTAINER, "python3", ENTRY, args.command)
    else:
        return run(args)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        print("[ERROR] " + str(error), file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        sys.exit(130)

#!/usr/bin/env python3
"""Check or incrementally build the competition workspace inside its container."""
import argparse
import fcntl
import hashlib
import json
import os
import shlex
from pathlib import Path
import subprocess
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
from prepare_workspace import prepare, GENERATED
import release_bundle

TARGETS = ("robot_competition", "kuavo_msgs", "ocs2_msgs", "humanoid_controllers",
           "humanoid_interface_ros", "robot_localization")
CMAKE_ARGS = ("-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_ASM_COMPILER=/usr/bin/as",
              "-Dpybind11_DIR=/opt/drake/lib/cmake/pybind11")
SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".ipp",
            ".tpp", ".cmake", ".in", ".msg", ".srv", ".action", ".cfg", ".cu",
            ".cuh", ".s", ".S", ".proto", ".a"}
REQUIRED = (
    "setup.bash",
    "lib/humanoid_interface_ros/humanoid_sqp_mpc",
    "lib/humanoid_interface_ros/humanoid_gait_switch_by_name",
    "lib/humanoid_interface_ros/humanoid_VR_hand_control",
    "lib/libnodelet_controller.so",
    "lib/libhumanoid_controllers.so",
    "lib/libhumanoid_wbc.so",
    "lib/libekf_localization_nodelet.so",
    "lib/python3/dist-packages/kuavo_msgs/msg/__init__.py",
    "lib/python3/dist-packages/ocs2_msgs/msg/__init__.py",
)
HINT = "请执行：./run_sim_competition.sh build"


def digest(path):
    with path.open("rb") as stream:
        value = hashlib.sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
        return value.hexdigest()


def inputs(root):
    # Include uncommitted/untracked additions and removals, not just Git HEAD.
    if (root / ".git").exists():
        names = subprocess.check_output(
            ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z", "--", "src"],
            cwd=root).decode().split("\0")
    else:
        # Debian/source archives do not carry Git metadata.
        names = [str(path.relative_to(root)) for path in (root / "src").rglob("*")
                 if path.is_file()]
    selected = {name for name in names if name and
                (Path(name).suffix in SUFFIXES or ".so" in Path(name).suffixes or
                 Path(name).name in ("CMakeLists.txt", "package.xml", "setup.py"))}
    selected.discard("src/" + str(GENERATED))
    selected.update({"src/robot_competition/scripts/build_workspace.py",
                     "src/robot_competition/scripts/prepare_workspace.py",
                     "src/robot_competition/scripts/release_bundle.py",
                     "installed/4pro/release.json",
                     "src/robot_competition/scripts/prepare_sdk_messages.py",
                     "src/openlet_4pro_overlay/manifest.json"})
    return {name: digest(root / name) for name in sorted(selected) if (root / name).is_file()}


def environment(image):
    packages = subprocess.check_output(["dpkg-query", "-W", "-f=${Package}=${Version}\n"])
    return {
        "image": image,
        "packages": hashlib.sha256(packages).hexdigest(),
        "machine": subprocess.check_output(["gcc", "-dumpmachine"]).decode().strip(),
        "compiler": subprocess.check_output(["gcc", "-dumpfullversion"]).decode().strip(),
        "python": list(sys.version_info[:2]),
        "flags": {key: os.environ.get(key, "") for key in
                  ("CC", "CXX", "CFLAGS", "CXXFLAGS", "CPPFLAGS", "LDFLAGS",
                   "CMAKE_PREFIX_PATH", "CMAKE_TOOLCHAIN_FILE")},
        "targets": list(TARGETS),
        "cmake_args": list(CMAKE_ARGS),
    }


def artifact(path):
    if not path.exists():
        return None
    if path.is_symlink():
        return {"link": os.readlink(path)}
    if path.is_file():
        return {"size": path.stat().st_size, "executable": bool(path.stat().st_mode & 0o111)}
    return None


def artifacts(root):
    result = {}
    for directory in (root / ".competition/devel",
                      root / ".competition/sdk/kuavo_humanoid_sdk/msg"):
        for path in directory.rglob("*"):
            if "__pycache__" in path.parts or path.suffix == ".pyc":
                continue
            value = artifact(path)
            if value is not None:
                result[str(path.relative_to(root))] = value
    return result


def load_record(path):
    try:
        record = json.loads(path.read_text())
        if record.get("version") == 1 and all(
                isinstance(record.get(key), dict) for key in ("inputs", "environment", "artifacts")):
            return record
    except (OSError, ValueError, AttributeError):
        pass
    return None


def missing_artifacts(root):
    bases = [root / ".competition/devel"]
    if not release_bundle.native(root):
        bases.append(root / "installed/4pro")
    return [name for name in REQUIRED if not any((base / name).is_file() for base in bases)]


def differences(root, record, source, env):
    reasons = []
    if record is None:
        reasons.append("没有可核验的成功构建记录，旧产物保留，需要先完成一次增量构建")
    else:
        changed = sorted(key for key in source.keys() | record["inputs"].keys()
                         if source.get(key) != record["inputs"].get(key))
        if changed:
            reasons.append("编译输入变化：" + "、".join(changed[:5]) +
                           (" 等 {} 项".format(len(changed)) if len(changed) > 5 else ""))
        if env != record["environment"]:
            reasons.append("镜像、编译环境或构建参数变化")
        damaged = [key for key, value in record["artifacts"].items() if artifact(root / key) != value]
        if damaged:
            reasons.append("构建产物缺失或变化：" + "、".join(damaged[:5]))
        profile = root / ".catkin_tools/profiles/competition/config.yaml"
        if not profile.is_file() or digest(profile) != record.get("profile"):
            reasons.append("competition 构建配置缺失或变化")
    missing = missing_artifacts(root)
    if missing:
        reasons.append("必要产物缺失：" + "、".join(missing[:5]))
    return reasons


def execute(root, image, build=False, jobs=8):
    underlay = release_bundle.underlay(root)
    prepare(root)
    record_path = root / ".competition/build-state.json"
    source, env = inputs(root), environment(image)
    record = load_record(record_path)
    reasons = differences(root, record, source, env)
    if not reasons:
        print("[可复用] 编译输入、环境和产物检查通过；无需重新编译，可以直接运行任务。", flush=True)
        return 0
    for reason in reasons:
        print("[需要构建] " + reason, flush=True)
    if not build:
        print(HINT, flush=True)
        return 1

    # A failed/interrupted build must never leave an old success record usable.
    if record_path.exists():
        record_path.unlink()
    print("[增量构建] 保留 build/devel 和已有缓存，不执行 clean。", flush=True)
    (Path.home() / ".config/lejuconfig").mkdir(parents=True, exist_ok=True)
    subprocess.run(["catkin", "config", "--profile", "competition", "--source-space", ".competition/src",
                    "--build-space", ".competition/build", "--devel-space", ".competition/devel",
                    "--log-space", ".competition/logs", "--extend", str(underlay),
                    "--cmake-args", *CMAKE_ARGS], cwd=root, check=True)
    command = ["catkin", "build", "--profile", "competition", *TARGETS, "--no-status", "-j" + str(jobs)]
    build_env = dict(os.environ)
    if record is None:
        # An interrupted first build may contain objects from before the overlay
        # was added, with newer mtimes than its preserved source files. Without a
        # success fingerprint those objects are not safe to reuse.
        command += ["--force-cmake", "--make-args", "-B"]
    if record is not None:
        changed = sorted(key for key in source.keys() | record["inputs"].keys()
                         if source.get(key) != record["inputs"].get(key))
        if changed:
            # Reconfigure for additions/deletions and CMake changes; Make still
            # reuses unaffected objects. -W also detects edits with restored mtimes.
            command += ["--force-cmake"]
        damaged = any((root / key).exists() and artifact(root / key) != value
                      for key, value in record["artifacts"].items())
        if env != record["environment"] or damaged:
            # Unknown ABI or damaged outputs can affect every target. Rebuild
            # through Make without deleting the workspace or its caches.
            command += ["--force-cmake"] if "--force-cmake" not in command else []
            command += ["--make-args", "-B"]
        elif changed:
            paths = []
            for name in changed:
                if name not in source:
                    continue
                paths.append(root / name)
                for prefix in ("src/openlet_4pro_overlay/src/", "src/"):
                    if name.startswith(prefix):
                        paths.append(root / ".competition/src" / name[len(prefix):])
                        break
            what_if = [argument for path in dict.fromkeys(paths)
                       for argument in ("-W", str(path))]
            # GNU Make does not propagate -W in MAKEFLAGS. CMake recursively
            # calls $(MAKE), so carry the same inputs through that variable.
            command += ["--make-args", *what_if]
            # Pass via environment: catkin flattens space-containing make args
            # while extracting -j flags, which would truncate MAKE=... .
            build_env["MAKE"] = shlex.join(["/usr/bin/make", *what_if])
    subprocess.run(command, cwd=root, env=build_env, check=True)
    subprocess.run([sys.executable, str(root / "src/robot_competition/scripts/prepare_sdk_messages.py")],
                   cwd=root, check=True)
    if source != inputs(root) or env != environment(image):
        raise RuntimeError("构建期间源码或环境发生变化，未写入成功记录；" + HINT)
    missing = missing_artifacts(root)
    if missing:
        raise RuntimeError("构建结束但必要产物仍缺失：" + "、".join(missing) + "；" + HINT)
    record = dict(version=1, inputs=source, environment=env, artifacts=artifacts(root),
                  profile=digest(root / ".catkin_tools/profiles/competition/config.yaml"))
    pending = record_path.with_suffix(".tmp")
    pending.write_text(json.dumps(record, ensure_ascii=False, indent=2) + "\n")
    pending.replace(record_path)
    print("[构建完成] 成功记录已更新；后续 setup/build 可以直接复用。", flush=True)
    return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("check", "build"))
    parser.add_argument("image", help="Immutable ID of the running container image")
    parser.add_argument("-j", type=int, default=8)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    (root / ".competition").mkdir(exist_ok=True)
    # Also serialize builds/checks across containers mounting this same workspace.
    with (root / ".competition/build-state.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return execute(root, args.image, args.mode == "build", args.j)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        print("[ERROR] " + str(error), file=sys.stderr)
        sys.exit(1)

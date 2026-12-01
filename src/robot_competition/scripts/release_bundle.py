#!/usr/bin/env python3
"""Validate the relocatable 4Pro underlay shipped with source-stripped releases."""
import argparse
import hashlib
import json
import os
import platform
from pathlib import Path
import subprocess

MAX_FILE_BYTES = 80 * 1024 * 1024

REQUIRED = ("CATKIN_IGNORE", "setup.bash", "lib/libhumanoid_wbc.so", "lib/libhumanoid_interface.so",
            "share/humanoid_estimation/params/ekf_template.yaml",
            "sdk/setup.py", "sdk/kuavo_humanoid_sdk/msg/kuavo_msgs/msg/__init__.py",
            "sdk/kuavo_humanoid_sdk/msg/ocs2_msgs/msg/__init__.py")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def native(root):
    return (root / "src/humanoid-control/humanoid_interface/package.xml").is_file()


def inventory(bundle):
    files = {}
    for path in sorted(bundle.rglob("*")):
        relative = path.relative_to(bundle)
        if relative.parts[0] == "sdk" and any(
                part.endswith(".egg-info") or part in ("build", "dist") for part in relative.parts[1:]):
            continue
        if "__pycache__" in path.parts or path.suffix == ".pyc" or relative in (Path("release.json"), Path("release.json.tmp")):
            continue
        if path.is_symlink() and bundle.resolve() not in path.resolve().parents:
            raise RuntimeError("4Pro 发版产物含外部链接: " + str(path))
        if path.is_file():
            if path.stat().st_size > MAX_FILE_BYTES:
                raise RuntimeError("4Pro 产物超过默认发版 80 MiB 限制: " + str(relative))
            files[str(path.relative_to(bundle))] = {"sha256": digest(path),
                                                    "executable": bool(path.stat().st_mode & 0o111)}
    return files


def create(root, bundle=None, **metadata):
    bundle = Path(bundle) if bundle is not None else root / "installed/4pro"
    for name in REQUIRED:
        if not (bundle / name).is_file():
            raise RuntimeError("4Pro 发版产物缺失: " + name)
    data = dict(version=2, architecture=platform.machine(),
                revision=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root).decode().strip(),
                files=inventory(bundle), **metadata)
    pending = bundle / "release.json.tmp"
    pending.write_text(json.dumps(data, indent=2) + "\n")
    pending.replace(bundle / "release.json")


def validate(root, bundle=None):
    bundle = Path(bundle) if bundle is not None else root / "installed/4pro"
    try:
        data = json.loads((bundle / "release.json").read_text())
    except (OSError, ValueError) as error:
        raise RuntimeError("缺少有效 installed/4pro 发版产物，请获取完整的 x86_64 发布包") from error
    if not isinstance(data, dict) or data.get("version") != 2 or data.get("architecture") != platform.machine():
        raise RuntimeError("installed/4pro 版本或 CPU 架构不匹配")
    files = inventory(bundle)
    if not all(name in files for name in REQUIRED) or not files or files != data.get("files"):
        raise RuntimeError("installed/4pro 文件缺失或校验失败，请重新获取完整发布包")
    return bundle


def check_public(root):
    """Fail a stripped x86 release before compiling/publishing incomplete binaries."""
    if platform.machine() != "x86_64" or native(root):
        return
    bundle = validate(root)
    revision = os.environ.get("CI_COMMIT_SHA")
    if revision and json.loads((bundle / "release.json").read_text()).get("revision") != revision:
        raise RuntimeError("installed/4pro 缓存与本次 CI 源版本不一致，请清除该流水线安装缓存并重新发版")


def underlay(root):
    return Path("/opt/ros/noetic") if native(root) else validate(root)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("create", "check", "check-public"))
    parser.add_argument("root", type=Path)
    args = parser.parse_args()
    {"create": create, "check": validate, "check-public": check_public}[args.mode](args.root.resolve())
    print("4Pro release bundle: " + args.mode + " OK")

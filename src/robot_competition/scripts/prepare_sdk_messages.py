#!/usr/bin/env python3
"""Bundle competition-generated ROS messages for a later SDK pip install."""
from pathlib import Path
import shutil
import tempfile

MESSAGE_PACKAGES = ("kuavo_msgs", "ocs2_msgs")
# Match the SDK installer's support for generated absolute message imports.
PACKAGE_INIT = """import os
import sys

package_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if package_path not in sys.path:
    sys.path.append(package_path)
"""


def prepare_sdk_messages(root, devel=None, sdk=None):
    root = Path(root)
    devel = Path(devel) if devel else root / ".competition/devel"
    sdk = Path(sdk) if sdk else root / ".competition/sdk"
    sources = {}
    for name in MESSAGE_PACKAGES:
        source = devel / "lib/python3/dist-packages" / name
        if not source.is_dir():
            source = devel / ".private" / name / "lib/python3/dist-packages" / name
        for required in ("__init__.py", "msg/__init__.py", "srv/__init__.py"):
            if not (source / required).is_file():
                raise FileNotFoundError("SDK 消息编译产物缺失，请先完成赛事 build: " + str(source / required))
        sources[name] = source

    shutil.copytree(root / "src/kuavo_humanoid_sdk", sdk, dirs_exist_ok=True,
                    ignore=lambda directory, names: [
                        name for name in names if name == "__pycache__" or
                        name.endswith((".pyc", ".egg-info")) or
                        (Path(directory).name == "kuavo_humanoid_sdk" and name == "msg")])
    shutil.copy2(root / "src/openlet_4pro_overlay/src/kuavo_humanoid_sdk/setup.py", sdk / "setup.py")
    destination = sdk / "kuavo_humanoid_sdk/msg"
    destination.mkdir(parents=True, exist_ok=True)
    (destination / "__init__.py").write_text((root / "src/openlet_4pro_overlay/src/kuavo_humanoid_sdk/kuavo_humanoid_sdk/msg/__init__.py").read_text())

    # Stage both packages before touching the previous output. Dereference any
    # catkin links so installation on the host does not depend on container paths.
    with tempfile.TemporaryDirectory(prefix=".sdk-messages-", dir=destination.parent) as staging:
        for name, source in sources.items():
            target = Path(staging) / name
            shutil.copytree(source, target, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
            (target / "__init__.py").write_text(PACKAGE_INIT)
        for name in MESSAGE_PACKAGES:
            target = destination / name
            if target.is_symlink():
                target.unlink()
            elif target.exists():
                shutil.rmtree(target)
            shutil.move(str(Path(staging) / name), str(target))
    print("SDK 消息已准备：kuavo_msgs、ocs2_msgs；安装目录：" + str(sdk))


if __name__ == "__main__":
    prepare_sdk_messages(Path(__file__).resolve().parents[3])

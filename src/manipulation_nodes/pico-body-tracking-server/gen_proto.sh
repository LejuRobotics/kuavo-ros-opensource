#!/bin/bash
# 用支持 proto3 optional 且兼容 protobuf 4.x/5.x 的 protoc（如 ubuntu-dev-26 的 protoc 3.21.12）
# 重新生成 PICO Python 协议并同步到 pico-body-tracking-server 与 wheel_arm_abs_vel。
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
PROTO_DIR="$SCRIPT_DIR/protos"
WHEEL_ARM_PICO_DIR="$SCRIPT_DIR/../../wheel_arm_abs_vel/scripts/pico_input"
PROTOC_BIN="${PROTOC:-protoc}"

cd "$PROTO_DIR"
mkdir -p python "$SCRIPT_DIR/scripts/core" "$SCRIPT_DIR/scripts/core/ros"

# 前置校验 protoc 版本：需要 [3.20, 4.0) 以原生支持 proto3 optional 并生成兼容 protobuf 4.x/5.x 的 _builder 代码（推荐 ubuntu-dev-26 的 3.21.12）
PROTOC_VER=$("$PROTOC_BIN" --version | awk '{print $2}')
python3 - "$PROTOC_VER" <<'PY'
import sys
parts = [int(x) for x in sys.argv[1].split(".")[:2]]
major, minor = (parts + [0, 0])[:2]
if not ((3, 20) <= (major, minor) < (4, 0)):
    sys.stderr.write(
        f"ERROR: protoc {sys.argv[1]} 不在支持范围 [3.20, 4.0)（过低不兼容 protobuf 4.x/5.x _builder，过高会生成 ValidateProtobufRuntimeVersion 导致运行期冲突），请在 ubuntu-dev-26（protoc 3.21.12）环境执行\n"
    )
    sys.exit(1)
PY

"$PROTOC_BIN" --proto_path=. --proto_path=/usr/include --python_out=python \
  body_tracking_extended.proto \
  delayed_diagnosis.proto \
  hand_wrench_srv.proto \
  pico_diagnostics.proto \
  voice_prompt_command.proto

if grep -q "ValidateProtobufRuntimeVersion" python/*_pb2.py; then
  echo "ERROR: 生成的 *_pb2.py 含 ValidateProtobufRuntimeVersion，将在 Ubuntu 20.04 触发运行期版本冲突，请换用 protoc 3.21.x" >&2
  exit 1
fi
if ! grep -q "from google.protobuf.internal import builder as _builder" python/body_tracking_extended_pb2.py; then
  echo "ERROR: 生成的 body_tracking_extended_pb2.py 缺少 _builder 风格导入，将在 protobuf 4.x/5.x 报错，请换用 protoc 3.21.x" >&2
  exit 1
fi

# 将同目录依赖改为包内/顶层双兼容导入，同时支持 from pico_input/core.ros import ... 与直接 import
python3 - "$PROTO_DIR/python/body_tracking_extended_pb2.py" <<'PY'
import re, sys
from pathlib import Path

path = Path(sys.argv[1])
text = path.read_text(encoding="utf-8")
local_mods = ("delayed_diagnosis_pb2", "hand_wrench_srv_pb2", "voice_prompt_command_pb2")
for mod in local_mods:
    pat = re.compile(rf"^import ({mod} as \S+)$", re.MULTILINE)
    text, count = pat.subn(r"if __package__:\n  from . import \1\nelse:\n  import \1", text)
    if count != 1:
        sys.stderr.write(f"ERROR: {path.name} 中未匹配到预期导入 {mod}（匹配次数={count}）\n")
        sys.exit(1)
path.write_text(text, encoding="utf-8")
PY

# 同步到旧骨骼服务目录
cp python/body_tracking_extended_pb2.py \
   python/delayed_diagnosis_pb2.py \
   python/hand_wrench_srv_pb2.py \
   python/voice_prompt_command_pb2.py \
   "$SCRIPT_DIR/scripts/core/ros/"
cp python/pico_diagnostics_pb2.py "$SCRIPT_DIR/scripts/core/"

# 同步到轮臂三刚体 PICO 网关目录
if [ -d "$WHEEL_ARM_PICO_DIR" ]; then
  cp python/body_tracking_extended_pb2.py \
     python/delayed_diagnosis_pb2.py \
     python/hand_wrench_srv_pb2.py \
     python/pico_diagnostics_pb2.py \
     python/voice_prompt_command_pb2.py \
     "$WHEEL_ARM_PICO_DIR/"
fi

if [ "${1:-}" = "--csharp" ]; then
  mkdir -p csharp
  "$PROTOC_BIN" --proto_path=/usr/include --proto_path=. --csharp_out=csharp *.proto
fi

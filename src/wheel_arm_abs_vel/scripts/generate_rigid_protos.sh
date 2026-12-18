#!/usr/bin/env bash
# Stage hand_pose/robot_info/robot_state/hand_wrench_srv protos for Focal protoc 3.6 compatibility.
set -eu
if [ "$#" -lt 2 ]; then
  echo "Usage: $0 <noitom_protos_dir> <output_dir>" >&2
  exit 2
fi
proto_src=$(cd "$1" && pwd)
output=$2
mkdir -p "$output"
stage=$(mktemp -d)
trap 'rm -rf "$stage"' EXIT
for name in hand_pose hand_wrench_srv robot_info robot_state; do
  sed -E 's/optional ([A-Z][A-Za-z0-9_]* )/\1/g; s@"protos/@"@g' \
    "$proto_src/$name.proto" > "$stage/$name.proto"
done
"${PROTOC:-protoc}" -I "$stage" --cpp_out="$output" \
  "$stage/hand_pose.proto" "$stage/hand_wrench_srv.proto" \
  "$stage/robot_info.proto" "$stage/robot_state.proto"

#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
  task|build)
    if [[ -z "${KUAVO_SIM_LOCK_FD:-}" ]]; then
      exec python3 "$ROOT/scripts/simulation_guard.py" bash "$0" "$@"
    fi
    ;;
esac
exec python3 "$ROOT/src/robot_competition/scripts/host.py" "$@"

#!/usr/bin/env python3
import os
# Small IK matrices must not spawn a BLAS thread pool beside the 1 kHz controller.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
import sys
from pathlib import Path

# Also supports stop/status before catkin has been built.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from robot_competition.cli import parse_args
from robot_competition.common.runner import main

if __name__ == "__main__":
    try:
        sys.exit(main(parse_args()))
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as error:
        print("[ERROR] " + str(error), file=sys.stderr)
        sys.exit(1)

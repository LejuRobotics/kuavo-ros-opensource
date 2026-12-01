#!/usr/bin/env python3
"""Execute Task 3 preprocessing only: retreat, right-arm ready, return."""

import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import time

import rospy


CURRENT_DIR = Path(__file__).resolve().parent
PACKAGE_DIR = CURRENT_DIR.parent
if str(PACKAGE_DIR) not in sys.path:
    sys.path.insert(0, str(PACKAGE_DIR))

from kuavo_humanoid_sdk import KuavoRobot, KuavoRobotState, KuavoSDK
from utils.trajectory_controller import TrajectoryController
from utils.arm_state import wait_for_first_arm_state

from utils.model_base_placement import ModelInitializationChassis
from utils.model_base_motion import close_chassis
from task3_model_initialize import run_initialization as place_and_prepare


DEFAULT_CONFIG = PACKAGE_DIR / "config/task3_initialization.json"
DEFAULT_SCENE = PACKAGE_DIR / (
    "models/biped_s400062/xml/task3.xml")


def wait_for_arm_state(robot_state, timeout=30.0):
    del robot_state
    return wait_for_first_arm_state(timeout=timeout)


def wait_for_controller_initialization(timeout=45.0):
    """Wait for SDK parameters and the controller's reset marker."""
    required_parameters = (
        "/armRealDof",
        "/headRealDof",
        "/legRealDof",
        "/waistRealDof",
        "/robot_init_state_param",
    )
    deadline = time.time() + float(timeout)
    while not rospy.is_shutdown() and time.time() < deadline:
        if all(rospy.has_param(name) for name in required_parameters):
            return
        rospy.sleep(0.1)
    missing = [
        name for name in required_parameters if not rospy.has_param(name)]
    raise RuntimeError(
        "timed out waiting for controller parameters: {}".format(missing))


def run_initialization(
        robot, robot_state, chassis, config, scene_path,
        motion_timeout=40.0, dry_run=False, trajectory=None,
        retain_owned_trajectory=False, on_trajectory_started=None):
    """Execute the one-time Task 3 retreat/ready/return preprocessing.

    ``trajectory`` is the workflow's shared arm publisher.  When it is omitted
    the stage builds and stops its own, which is what running this file alone
    still does.  In the merged workflow the shared publisher is reseeded with
    the same live measurement and left running, so ``/kuavo_arm_traj`` does not
    break between this stage and the first grasp.
    """
    del scene_path, motion_timeout
    initial_arm = wait_for_arm_state(robot_state)
    if dry_run:
        return tuple(chassis.pose()), initial_arm

    owns_trajectory = trajectory is None
    if owns_trajectory:
        trajectory = TrajectoryController(robot, initial_positions=initial_arm)
        if on_trajectory_started is not None:
            on_trajectory_started(trajectory)
    try:
        return place_and_prepare(robot_state, chassis, config, trajectory)
    finally:
        if owns_trajectory and not retain_owned_trajectory:
            trajectory.stop()


def init_runtime(args):
    """Perform the one-time ROS/SDK setup shared by every Task 3 stage."""
    rospy.init_node("task3_initialize", anonymous=False)
    wait_for_controller_initialization()
    if not KuavoSDK().Init(options=KuavoSDK.Options.WithIK):
        raise RuntimeError("KuavoSDK initialization failed")
    robot = KuavoRobot()
    robot_state = KuavoRobotState()
    chassis = ModelInitializationChassis(
        linear_speed=args.linear_speed,
        angular_speed=0.20,
        minimum_linear_speed=min(
            args.minimum_linear_speed, args.linear_speed),
        minimum_angular_speed=0.06,
        position_tolerance=args.position_tolerance,
        yaw_tolerance_deg=3.0,
    )
    chassis.wait_until_ready(timeout=30.0)
    return SimpleNamespace(
        robot=robot,
        robot_state=robot_state,
        chassis=chassis,
    )


def main(runtime=None, argv=None, retain_trajectory=False):
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--linear-speed", type=float, default=0.20)
    parser.add_argument("--minimum-linear-speed", type=float, default=0.08)
    parser.add_argument("--position-tolerance", type=float, default=0.03)
    parser.add_argument("--motion-timeout", type=float, default=40.0)
    parser.add_argument("--dry-run", action="store_true")
    # Called from the merged workflow the stage must not read the entry
    # point's command line.
    merged = runtime is not None
    args = parser.parse_args([] if merged else argv)

    with args.config.open("r", encoding="utf-8") as stream:
        config = json.load(stream)
    if config.get("schema_version") != 1:
        raise RuntimeError("unsupported Task 3 initialization config schema")

    if runtime is None:
        runtime = init_runtime(args)
    # Only preparation uses direct placement. The merged task keeps its
    # ordinary chassis controller for all subsequent navigation stages.
    initialization_chassis = (ModelInitializationChassis(
        linear_speed=args.linear_speed, angular_speed=0.20,
        minimum_linear_speed=args.minimum_linear_speed,
        minimum_angular_speed=0.06,
        position_tolerance=args.position_tolerance, yaw_tolerance_deg=3.0)
        if merged else runtime.chassis)
    try:
        initialization_chassis.wait_until_ready(timeout=30.0)
        run_initialization(
            runtime.robot, runtime.robot_state, initialization_chassis, config,
            args.scene,
            motion_timeout=args.motion_timeout, dry_run=args.dry_run,
            trajectory=getattr(runtime, "trajectory", None),
            retain_owned_trajectory=retain_trajectory,
            on_trajectory_started=(
                (lambda value: setattr(runtime, "trajectory", value))
                if retain_trajectory else None))
    finally:
        close_chassis(initialization_chassis)



if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass

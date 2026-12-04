#!/usr/bin/env python3
"""Exercise the Quest3 trigger-to-MuJoCo hand path for issue #5440."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import rospy
from kuavo_msgs.msg import VrHandCommand, robotHandPosition
from noitom_hi5_hand_udp_python.msg import JoySticks
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool


BAG = "/inputs/bag/2026-12-02-15-04-19_30.bag"
ROBOT_VERSION = "300055"


class HandObservation:
    def __init__(self):
        self.lock = threading.Lock()
        self.commands = []
        self.states = []

    def command_callback(self, message):
        with self.lock:
            self.commands.append((message.session_id, tuple(message.command.left_hand_position),
                                  tuple(message.command.right_hand_position)))

    def state_callback(self, message):
        with self.lock:
            self.states.append(tuple(message.position))

    def snapshot(self):
        with self.lock:
            return list(self.commands), list(self.states)


def start_logged_process(command, log_path):
    log_file = open(log_path, "w", encoding="utf-8")
    process = subprocess.Popen(command, stdout=log_file, stderr=subprocess.STDOUT,
                               start_new_session=True)
    return process, log_file


def stop_process(process, log_file):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)
    log_file.close()


def configure_drake_pythonpath():
    candidates = (
        Path("/opt/drake/lib/python3.8/site-packages"),
        Path("/opt/drake/share/drake/bindings"),
    )
    drake_paths = [str(path) for path in candidates if path.exists()]
    if drake_paths:
        current_paths = os.environ.get("PYTHONPATH", "").split(os.pathsep)
        os.environ["PYTHONPATH"] = os.pathsep.join(
            drake_paths + [path for path in current_paths if path])


def prime_ik_with_recorded_pose_and_trigger(results_dir, scenario):
    pose_bag, pose_log = start_logged_process(
        ["rosbag", "play", "--quiet", "--duration", "0.5", BAG,
         "--topics", "/leju_quest_bone_poses"],
        results_dir / (scenario + "_pose_primer.log"))
    try:
        pose_bag.wait(timeout=10)
    except subprocess.TimeoutExpired as error:
        stop_process(pose_bag, pose_log)
        raise RuntimeError("recorded Quest pose primer exceeded 10 seconds") from error
    if pose_bag.returncode != 0:
        pose_log.close()
        raise RuntimeError("Quest pose primer exited with status {}".format(
            pose_bag.returncode))
    pose_log.close()

    publisher = rospy.Publisher("/quest_joystick_data", JoySticks, queue_size=10)
    connection_deadline = time.monotonic() + 10.0
    while publisher.get_num_connections() == 0 and time.monotonic() < connection_deadline:
        time.sleep(0.05)
    if publisher.get_num_connections() == 0:
        publisher.unregister()
        raise RuntimeError("IK did not subscribe to Quest joystick input")

    # Establish the Quest joystick input path while leaving both hands open.
    # The recorded issue bag presses both triggers, so priming at 1.0 would
    # move the simulated hand before the baseline state is captured.
    message = JoySticks(left_trigger=0.0, right_trigger=0.0)
    rate = rospy.Rate(50)
    publish_deadline = time.monotonic() + 1.5
    while time.monotonic() < publish_deadline:
        publisher.publish(message)
        rate.sleep()
    publisher.unregister()
    time.sleep(0.5)


def verify_simulated_hand_controller(observation):
    publisher = rospy.Publisher(
        "/control_robot_hand_position", robotHandPosition, queue_size=10)
    connection_deadline = time.monotonic() + 10.0
    while publisher.get_num_connections() == 0 and time.monotonic() < connection_deadline:
        time.sleep(0.05)
    if publisher.get_num_connections() == 0:
        publisher.unregister()
        raise RuntimeError("MuJoCo did not subscribe to hand controller commands")

    _, before_states = observation.snapshot()
    if not before_states:
        publisher.unregister()
        raise RuntimeError("MuJoCo hand state topic produced no observations")
    baseline_state = before_states[-1]
    before_count = len(before_states)
    command = robotHandPosition()
    command.left_hand_position = [100] * 6
    command.right_hand_position = [100] * 6
    rate = rospy.Rate(50)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        publisher.publish(command)
        rate.sleep()
    time.sleep(0.5)
    _, closed_states = observation.snapshot()
    moved = any(state != baseline_state for state in closed_states[before_count:])

    command.left_hand_position = [0] * 6
    command.right_hand_position = [0] * 6
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        publisher.publish(command)
        rate.sleep()
    publisher.unregister()
    time.sleep(0.5)
    print("MuJoCo hand-controller preflight changed_state={}".format(moved))
    if not moved:
        raise RuntimeError("MuJoCo hand model did not respond to controller commands")


def run(scenario):
    configure_drake_pythonpath()
    results_dir = Path(os.environ.get("ISSUE_5440_RESULTS", "/results"))
    results_dir.mkdir(parents=True, exist_ok=True)
    master, master_log = start_logged_process(
        ["roscore"], results_dir / (scenario + "_roscore.log"))
    simulator = vr_launch = bag_play = None
    simulator_log = vr_log = bag_log = None
    try:
        rospy.init_node("issue_5440_vr_hand_e2e", anonymous=True, disable_signals=True)
        try:
            rospy.wait_for_service("/rosout/get_loggers", timeout=30)
        except rospy.ROSException as error:
            raise RuntimeError("ROS master did not become ready") from error

        workspace = Path(__file__).resolve().parents[2]
        robot_config = workspace / "src/kuavo_assets/config/kuavo_v{}/kuavo.json".format(
            ROBOT_VERSION)
        rospy.set_param("/robot_version", int(ROBOT_VERSION))
        rospy.set_param("/kuavo_configuration", robot_config.read_text(encoding="utf-8"))

        # This minimal MuJoCo launch has no WBC publishing /joint_cmd. Enable
        # its pure simulation loop so actuator callbacks, including the hand,
        # are applied on every physics step.
        rospy.set_param("/pure_sim", True)
        simulator, simulator_log = start_logged_process(
            ["roslaunch", "mujoco_cpp", "mujoco_sim.launch",
             "robot_version:=" + ROBOT_VERSION],
            results_dir / (scenario + "_mujoco.log"))
        try:
            rospy.wait_for_service("/sim_start", timeout=90)
            scene_path = rospy.get_param("/legged_robot_scene_param")
            if "biped_s" + ROBOT_VERSION not in scene_path:
                raise AssertionError("MuJoCo loaded unexpected model scene: {}".format(
                    scene_path))
            start_simulation = rospy.ServiceProxy("/sim_start", SetBool)
            if not start_simulation(True).success:
                raise RuntimeError("MuJoCo did not acknowledge simulation start")
            rospy.wait_for_message("/dexhand/state", JointState, timeout=90)
        except rospy.ROSException as error:
            raise RuntimeError("MuJoCo hand state did not become ready") from error

        observation = HandObservation()
        rospy.Subscriber("/quest3/hand_command", VrHandCommand,
                         observation.command_callback, queue_size=100)
        rospy.Subscriber("/dexhand/state", JointState,
                         observation.state_callback, queue_size=100)
        verify_simulated_hand_controller(observation)

        vr_command = [
            "roslaunch", "noitom_hi5_hand_udp_python", "launch_quest3_ik.launch",
            "robot_version:=" + ROBOT_VERSION, "ee_type:=qiangnao",
            "use_step_turning:=true",
        ]
        if scenario == "fixed":
            vr_command.append("send_srv:=0")
        vr_launch, vr_log = start_logged_process(
            vr_command, results_dir / (scenario + "_quest3_ik.log"))
        try:
            rospy.wait_for_service("/quest3/set_arm_mode_changing", timeout=60)
        except rospy.ROSException as error:
            raise RuntimeError("Quest3 IK service did not become ready") from error

        if scenario == "fixed":
            try:
                rospy.wait_for_service("/dexhand/set_vr_hand_session", timeout=30)
            except rospy.ROSException as error:
                raise RuntimeError("MuJoCo hand-session service did not become ready") from error

        time.sleep(2.0)
        prime_ik_with_recorded_pose_and_trigger(results_dir, scenario)
        _, before_states = observation.snapshot()
        if not before_states:
            raise RuntimeError("MuJoCo hand state topic produced no observations")
        baseline_state = before_states[-1]
        commands_before_bag = len(observation.snapshot()[0])

        bag_play, bag_log = start_logged_process(
            ["rosbag", "play", "--quiet", BAG, "--topics",
             "/quest_joystick_data", "/leju_quest_bone_poses"],
            results_dir / (scenario + "_bag_play.log"))
        try:
            bag_play.wait(timeout=45)
        except subprocess.TimeoutExpired as error:
            raise RuntimeError("issue joystick bag playback exceeded 45 seconds") from error
        if bag_play.returncode != 0:
            raise RuntimeError("rosbag play exited with status {}".format(bag_play.returncode))
        time.sleep(2.0)

        commands, states = observation.snapshot()
        commands_during_bag = commands[commands_before_bag:]
        states_during_bag = states[len(before_states):]
        max_state_delta = max(
            (abs(value - baseline_value)
             for state in states_during_bag
             for value, baseline_value in zip(state, baseline_state)),
            default=0.0)
        changed_state = max_state_delta > 5.0
        latest_state = states[-1] if states else ()
        nonempty_sessions = [session for session, _, _ in commands_during_bag if session]
        first_command = commands_during_bag[0] if commands_during_bag else None
        last_command = commands_during_bag[-1] if commands_during_bag else None
        print("scenario={} robot_version={} scene={} bag={} hand_commands_during_bag={} nonempty_sessions={} state_samples={} max_state_delta={} state_changed={} baseline_state={} latest_state={} first_command={} last_command={}".format(
            scenario, ROBOT_VERSION, scene_path, BAG, len(commands_during_bag),
            len(nonempty_sessions), len(states), max_state_delta, changed_state,
            baseline_state, latest_state,
            first_command, last_command))

        if scenario == "baseline":
            if commands_during_bag:
                raise AssertionError("pre-fix launch unexpectedly published VR hand commands")
            if changed_state:
                raise AssertionError("pre-fix launch unexpectedly changed the simulated hand state")
            print("EXPECTED_FAIL_REPRODUCED: empty launch session suppressed every VR hand command")
            return

        if not commands_during_bag:
            raise AssertionError("fixed launch published no VR hand commands")
        if len(nonempty_sessions) != len(commands_during_bag):
            raise AssertionError("one or more VR hand commands had an empty session ID")
        if not changed_state:
            raise AssertionError("MuJoCo /dexhand/state did not change during trigger playback")
        print("PASS: Quest3 trigger commands reached the MuJoCo hand and changed its state")
    finally:
        if bag_play is not None:
            stop_process(bag_play, bag_log)
        if vr_launch is not None:
            stop_process(vr_launch, vr_log)
        if simulator is not None:
            stop_process(simulator, simulator_log)
        stop_process(master, master_log)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", choices=("baseline", "fixed"), required=True)
    run(parser.parse_args().scenario)

#!/usr/bin/env python3
"""Validate a competition BAG (--task 1/2/3; default 1), including measured frame rate for all three cameras."""
import argparse
import cv2
import math
from pathlib import Path
import rosbag
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("bag")
parser.add_argument("--task", type=int, choices=(1, 2, 3), default=1)
args = parser.parse_args()
joint_count = 48 if args.task == 3 else 30
cameras = ("/cam_h/color/image_raw/compressed", "/cam_l/color/image_raw/compressed", "/cam_r/color/image_raw/compressed")
with rosbag.Bag(args.bag) as bag:
    topics = bag.get_type_and_topic_info().topics
    expected = set(cameras) | {t.replace("/image_raw/compressed", "/camera_info") for t in cameras}
    expected |= {"/joint_cmd", "/joint_states", "/tf", "/tf_static", "/kuavo_arm_traj", "/sensors_data_raw"}
    expected |= ({"/dexhand/state", "/dexhand/commanded_position", "/control_robot_hand_position"}
                 if args.task == 3 else {"/gripper/state", "/gripper/command"})
    assert set(topics) == expected, ("unexpected/missing topics", set(topics) - expected, expected - set(topics))
    for topic in expected:
        assert topics[topic].message_count > 0, topic
    for topic in (*cameras, "/joint_cmd", "/joint_states", "/tf", "/kuavo_arm_traj"):
        assert topics[topic].message_count > 100, topic
    jpeg_bytes, raw_bytes = 0, 0
    for topic in cameras:
        stamps, frame_ids, payload_bytes = [], {}, 0
        info_topic = topic.replace("/image_raw/compressed", "/camera_info")
        infos = {m.header.stamp.to_nsec(): m for _, m, _ in bag.read_messages(topics=[info_topic])}
        assert topics[topic].msg_type == "sensor_msgs/CompressedImage", topic
        for _, message, _ in bag.read_messages(topics=[topic]):
            assert message.format == "rgb8; jpeg compressed bgr8", message.format
            pixels = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
            assert pixels is not None and pixels.shape == (480, 640, 3), topic
            assert message.data[:2] == b"\xff\xd8", "not a JPEG stream"
            stamps.append(message.header.stamp.to_sec())
            frame_ids[message.header.stamp.to_nsec()] = message.header.frame_id
            payload_bytes += len(message.data)
        # Ignore only recorder connection/closing prefixes and suffixes.
        first, last = max(min(frame_ids), min(infos)), min(max(frame_ids), max(infos))
        paired = [stamp for stamp in frame_ids if first <= stamp <= last]
        assert paired and all(stamp in infos for stamp in paired), "missing matching camera_info"
        fovy = 85 if topic == cameras[0] else 95
        focal = 240 / math.tan(math.radians(fovy / 2))
        for stamp in paired:
            info = infos[stamp]
            assert (info.width, info.height) == (640, 480)
            assert info.header.frame_id == frame_ids[stamp]
            np.testing.assert_allclose(info.K, [focal, 0, 320, 0, focal, 240, 0, 0, 1])
            np.testing.assert_allclose(info.P, [focal, 0, 320, 0, 0, focal, 240, 0, 0, 0, 1, 0])
            np.testing.assert_allclose(info.R, np.eye(3).ravel())
            assert info.distortion_model == "plumb_bob" and not any(info.D)
        intervals = np.diff(stamps)
        rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
        assert np.all(intervals > 0), "nonmonotonic camera timestamps"
        assert 29.5 <= rate <= 30.5, (topic, rate)
        assert intervals.max() < .1, (topic, "camera stall", intervals.max())
        jpeg_bytes += payload_bytes
        raw_bytes += len(stamps) * 640 * 480 * 3
        print("{}: {:.2f} fps, {} frames, maximum gap {:.1f} ms, mean JPEG {:.1f} KB".format(
            topic, rate, len(stamps), intervals.max() * 1000, payload_bytes / len(stamps) / 1000))
    print("Image payload: {:.1f} MB JPEG versus {:.1f} MB raw RGB ({:.1f}x smaller); BAG {:.1f} MB".format(
        jpeg_bytes / 1e6, raw_bytes / 1e6, raw_bytes / jpeg_bytes, Path(args.bag).stat().st_size / 1e6))
    commands, states = 0, 0
    for topic, message, _ in bag.read_messages(topics=["/joint_cmd", "/joint_states"]):
        if topic == "/joint_cmd":
            assert message.header.frame_id == "competition_final_tau_v1"
            for field in ("joint_q", "joint_v", "tau", "tau_max", "tau_ratio", "joint_kp", "joint_kd", "control_modes"):
                assert len(getattr(message, field)) == joint_count, field
            assert not any(message.joint_kp) and not any(message.joint_kd)
            assert all(mode == 2 for mode in message.control_modes)
            assert all(ratio == 1 for ratio in message.tau_ratio)
            assert np.all(np.isfinite(message.tau))
            assert np.all(np.abs(message.tau) <= message.tau_max)
            commands += 1
        else:
            assert len(message.name) == len(message.position) == len(message.velocity) == len(message.effort) == joint_count
            assert np.all(np.isfinite([message.position, message.velocity, message.effort]))
            states += 1
    assert commands > 1000 and states > 1000
    print("final torque commands: {}; measured joint states: {}".format(commands, states))
# Exact per-step association is also checked from the BAG + sidecar by recording_ros_smoke.py.
# The training BAG intentionally excludes the internal association topic.
print("PASS: requested topic whitelist, final torque/state format and three 30 fps cameras")

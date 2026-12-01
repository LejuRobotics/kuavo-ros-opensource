#!/usr/bin/env python3
"""Measure actual arm motion from BAG feedback, retaining its available bandwidth."""
import argparse
import json
import numpy as np
import rosbag
from scipy.signal import butter, sosfiltfilt

parser = argparse.ArgumentParser()
parser.add_argument("bags", nargs="+")
parser.add_argument("--start", type=float, default=18.,
                    help="seconds after first state; skip conveyor wait before arm motion")
args = parser.parse_args()
for name in args.bags:
    stamps, positions, velocities, sensor_times = [], [], [], {}
    with rosbag.Bag(name) as bag:
        for topic, msg, _ in bag.read_messages(topics=["/joint_states", "/sensors_data_raw"]):
            if topic == "/sensors_data_raw":
                sensor_times[msg.header.stamp.to_nsec()] = msg.sensor_time.to_sec()
            else:
                stamps.append(msg.header.stamp.to_nsec())
                positions.append(msg.position)
                velocities.append(msg.velocity)
    # Header stamps are wall-clock publication times; use acquisition time
    # when it exists for every joint sample, avoiding scheduling-induced jitter.
    physical = bool(sensor_times)
    if physical:
        sensor_stamps = sorted(sensor_times)
        valid = [i for i, stamp in enumerate(stamps)
                 if sensor_stamps[0] <= stamp <= sensor_stamps[-1]]
        positions = [positions[i] for i in valid]
        velocities = [velocities[i] for i in valid]
        stamps = [stamps[i] for i in valid]
        # Interpolate acquisition time only for isolated missing sensor messages.
        times = np.interp(stamps, sensor_stamps, [sensor_times[t] for t in sensor_stamps])
    else:
        times = np.array(stamps) * 1e-9
    times -= times[0]
    q, v = np.array(positions), np.array(velocities)
    assert len(times) > 100 and np.all(np.diff(times) > 0)
    fs = min(1000., round(1 / np.median(np.diff(times))))
    assert fs > 12 and times[-1] > args.start + 1
    grid = np.arange(2., times[-1] - .2, 1 / fs)
    sampled = np.stack([np.interp(grid, times, v[:, i]) for i in range(19, 26)], axis=1)
    ripple = sosfiltfilt(butter(4, 5, fs=fs, output="sos", btype="highpass"), sampled, axis=0)
    active = grid >= args.start
    rms = np.sqrt(np.mean(ripple[active]**2, axis=0))
    print(json.dumps(dict(
        bag=name, sample_hz=fs, timebase="sensor_time" if physical else "header.stamp",
        start_seconds=args.start, duration=times[-1],
        arm_velocity_peak=np.max(np.abs(v[:, 19:26]), axis=0).tolist(),
        arm_velocity_ripple_rms=rms.tolist(),
        wrist_ripple_rms=float(np.sqrt(np.mean(rms[4:]**2))),
        gripper_max_abs_angle=np.max(np.abs(q[:, 28:]), axis=0).tolist()
            if q.shape[1] == 30 else None)), flush=True)

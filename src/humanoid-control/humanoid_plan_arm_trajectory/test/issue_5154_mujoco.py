#!/usr/bin/env python3
"""Run against a standing v53 MuJoCo with the action, G12 and WebSocket nodes.

Pass the local T26 tact file (same name and contents as on the server) and
the QA 17-43-35_11.bag containing the RR+A press. Start in auto-swing mode.
"""
import argparse
import asyncio
import hashlib
import json
import math
import statistics
import time
from pathlib import Path

import rosbag
import rospy
import websockets
from h12pro_controller_node.msg import h12proRemoteControllerChannel
from humanoid_plan_arm_trajectory.msg import RobotActionState
from kuavo_msgs.msg import jointCmd
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


def read_rr_a(bag_path):
    # Original recording, 2026-11-18 17:43:43.500–44.500 CST.
    start = rospy.Time(1794995023, 500000000)
    with rosbag.Bag(str(bag_path)) as bag:
        frames = [(stamp.to_sec(), msg) for _, msg, stamp in bag.read_messages(
            topics=['/h12pro_channel'], start_time=start, end_time=start + rospy.Duration(1))]
    if not frames:
        raise ValueError('RR+A frames missing from the QA bag')
    return frames


async def wait_for_completion(states, start):
    deadline = start + 25
    while time.monotonic() < deadline:
        updated = [state for stamp, state in states if stamp >= start]
        if updated and updated[-1] == 0:
            raise RuntimeError('Action reported failure')
        if 1 in updated and updated[-1] == 2:
            return
        await asyncio.sleep(0.05)
    raise TimeoutError('Missing running/completed action states')


async def run(args):
    rospy.init_node('qa5154_mujoco_test', anonymous=True)
    if rospy.get_param('/real') is not False or rospy.get_param('/robot_version') != 53:
        raise RuntimeError('This test requires a v53 simulation')
    frames = read_rr_a(args.input_bag)
    states, modes, targets, commands = [], [], [], []
    rospy.Subscriber('/robot_action_state', RobotActionState,
                     lambda m: states.append((time.monotonic(), m.state)))
    rospy.Subscriber('/humanoid/mpc/arm_control_mode', Float64MultiArray,
                     lambda m: modes.append((time.monotonic(), tuple(m.data))))
    rospy.Subscriber('/kuavo_arm_traj', JointState,
                     lambda m: targets.append((time.monotonic(), m.position[10])))
    rospy.Subscriber('/joint_cmd', jointCmd,
                     lambda m: commands.append((time.monotonic(), math.degrees(m.joint_q[23]))))
    remote = rospy.Publisher('/h12pro_channel', h12proRemoteControllerChannel, queue_size=50)
    await asyncio.sleep(1)
    if not modes or modes[-1][1] != (1, 1) or not remote.get_num_connections():
        raise RuntimeError('Auto-swing mode and a connected G12 node are required')

    preview = {'cmd': 'preview_action', 'data': {
        'action_filename': args.tact.name,
        'action_file_MD5': hashlib.md5(args.tact.read_bytes()).hexdigest(),
    }}
    async with websockets.connect(args.websocket) as ws:
        start = time.monotonic()
        await ws.send(json.dumps(preview))
        deadline = start + 10
        while True:
            response = json.loads(await asyncio.wait_for(ws.recv(), deadline - time.monotonic()))
            if response.get('cmd') == 'preview_action':
                if response['data']['code'] != 0:
                    raise RuntimeError(f'Preview rejected: {response}')
                break
        await wait_for_completion(states, start)
        if not targets or abs(targets[-1][1] + 15.47) > 0.1:
            raise AssertionError('Expected the T26 right-elbow end pose')
        for action in ('after preview', 'after normal reset'):
            await asyncio.sleep(3)
            start = time.monotonic()
            for stamp, msg in frames:
                due = start + (stamp - frames[0][0])
                await asyncio.sleep(max(0, due - time.monotonic()))
                remote.publish(msg)
            await wait_for_completion(states, start)

            # Both times are arrivals at this observer. Restrict the assertion
            # to commands before the first new arm trajectory sample.
            entry = next(t for t, mode in modes if t > start and mode == (2, 2))
            first = next(t for t, _ in targets if t > start)
            base = [q for t, q in commands if entry - 0.060 <= t < entry - 0.010]
            window = [q for t, q in commands if entry <= t < first]
            if len(base) < 2 or len(window) < 2:
                raise AssertionError('Insufficient right-elbow samples during handover')
            reference = statistics.median(base)
            peak = max(abs(q - reference) for q in window)
            print(f'{action}: {1000 * (first - entry):.1f} ms, peak {peak:.3f} deg')
            if peak >= 0.5:
                raise AssertionError(f'{action}: right elbow moved {peak:.3f} deg before the first frame')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tact', type=Path)
    parser.add_argument('input_bag', type=Path)
    parser.add_argument('--websocket', default='ws://127.0.0.1:8888')
    asyncio.run(run(parser.parse_args()))

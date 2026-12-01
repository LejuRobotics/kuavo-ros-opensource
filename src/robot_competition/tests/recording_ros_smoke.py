#!/usr/bin/env python3
"""Collect one real task into a validation directory using an isolated ROS master."""
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'
os.environ['MUJOCO_GL'] = 'egl'
os.environ['COMPETITION_HEADLESS'] = '1'
import argparse
import contextlib
import json
from pathlib import Path
import sys

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'python'))
import rospy
from robot_competition.tasks import task1
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.runner import action_round


class CheckedTask:
    @staticmethod
    @contextlib.contextmanager
    def prepare(seed, guard, mode="collect"):
        with task1.prepare(seed, guard, mode) as environment:
            yield environment
            # Catch failures during recorder shutdown/audit as well as in action.
            environment.check()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--seed', type=int, default=47)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with ShutdownGuard(0), ModelMaster():
        rospy.init_node('recording_validation', disable_signals=True)
        store = ScoreStore(args.output / 'scores', 'collect', 1)
        with (args.output / 'children.log').open('w') as log:
            assert action_round(CheckedTask, args.seed, store, 'collect', 1, args.output / 'bags', log)
        metadata = json.loads(sorted((args.output / 'bags/task1').glob('task1_*.json'))[-1].read_text())
        assert metadata['audit']['status'] == 'passed'
        assert {'/sensors_data_raw', '/gripper/state', '/gripper/command'} <= set(metadata['audit']['topics'])
        assert metadata['audit']['tf_lookups'] > 0
        assert metadata['task_start_ros_ns'] > metadata['bag_start_ros_ns']
        import rosbag
        import numpy as np
        bag_path = sorted((args.output / 'bags/task1').glob('task1_*.bag'))[-1]
        commands, states = {}, {}
        with rosbag.Bag(str(bag_path)) as bag:
            topics = bag.get_type_and_topic_info().topics
            assert len(topics) == 14 and {'/sensors_data_raw', '/gripper/state', '/gripper/command'} <= set(topics)
            for topic, msg, _ in bag.read_messages(topics=['/joint_cmd', '/joint_states']):
                if topic == '/joint_cmd':
                    commands[(msg.header.seq, msg.header.stamp.to_nsec())] = msg.tau
                else:
                    states[msg.header.stamp.to_nsec()] = msg.effort
        count = 0
        for seq, stamp, simulation, state in metadata['run']['applied_commands']['samples']:
            if metadata['task_start_ros_ns'] <= state <= metadata['task_end_ros_ns']:
                np.testing.assert_allclose(commands[(seq, stamp)], states[state], atol=1e-12)
                count += 1
        assert count > 30000, count
        assert metadata['run']['start_state']['readiness']['head_error_deg'] <= .1
        print('PASS exact applied command/state associations:', count, flush=True)
        print('PASS real collection: waiting data, complete TF, aligned images, task metadata', flush=True)


if __name__ == '__main__':
    main()

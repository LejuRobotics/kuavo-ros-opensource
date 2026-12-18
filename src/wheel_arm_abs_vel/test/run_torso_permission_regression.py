#!/usr/bin/env python3
"""Run the production solver fixture against a private localhost ROS master."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xmlrpc.client

binary, model, scenario, *extra = sys.argv[1:]
package = Path(__file__).resolve().parents[1]
with socket.socket() as sock:
    sock.bind(('127.0.0.1', 0))
    port = sock.getsockname()[1]
env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:%d' % port,
           ROS_IP='127.0.0.1')
env.pop('ROS_HOSTNAME', None)
with tempfile.TemporaryDirectory(prefix='torso-regression-') as tmp:
    env['ROS_HOME'] = tmp
    with open(Path(tmp) / 'master.log', 'w') as log:
        master = subprocess.Popen(['roscore', '-p', str(port)], env=env,
                                  stdout=log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        try:
            client = xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
            for _ in range(100):
                if master.poll() is not None:
                    raise RuntimeError('private ROS master exited')
                try:
                    if client.getPid('/torso_regression')[0] == 1:
                        break
                except OSError:
                    pass
                time.sleep(.1)
            else:
                raise RuntimeError('private ROS master timeout')
            # The node constructor requires the validated model contract that
            # production launches provide; resolve it read-only like the
            # absolute-record fixture does.
            contract = subprocess.check_output([
                sys.executable, str(package/'scripts/resolve_velocity_model.py'),
                '--robot-version', model,
                '--assets', str(package.parent/'kuavo_assets'),
                '--wheel-interface',
                str(package.parent/'humanoid-wheel-control/humanoid_wheel_interface'),
                '--overlay-dir', str(package/'config')], env=env, text=True)
            client.setParam('/torso_regression',
                            '/whole_body_velocity_ik/model_contract_json', contract)
            subprocess.run(['rosparam', 'load', str(package / 'config/fixed_base_18d.yaml'),
                            '/torso_permission_test'], env=env, check=True)
            # Resolve model calibration as production does, on a private master.
            os.environ.update(ROS_MASTER_URI=env['ROS_MASTER_URI'], ROS_HOME=tmp, ROS_IP='127.0.0.1')
            os.environ.pop('ROS_HOSTNAME', None)
            import roslaunch.config
            rigid_scenarios = ('rigid_world', 'rigid_world_floor_pick', 'rigid_world_21d', 'rigid_world_21d_synergy')
            launch_name = 'quest_rigid_controller.launch'
            launch_args = ['robot_version:=' + model]
            if launch_name == 'quest_rigid_controller.launch':
                launch_args.extend(['real:=false', 'start_controller:=true'])
            if scenario in ('rigid_world', 'rigid_world_floor_pick'):
                launch_args.extend(['enable_reachability_base:=false', 'base_locked:=true'])
            if scenario == 'rigid_world_21d':
                launch_args.extend(['enable_reachability_base:=true', 'base_locked:=false'])
            elif scenario == 'rigid_world_21d_synergy':
                launch_args.extend(['whole_body_mode:=synergy', 'base_locked:=false'])
            elif scenario == 'rigid_world_floor_pick':
                launch_args.extend(['waist_limit_profile:=floor_pick'])
            config = roslaunch.config.load_config_default(
                [(str(package / 'launch' / launch_name), launch_args)], None, verbose=False)
            ik_namespace = '/rigid_velocity_ik/'
            for key, param in config.params.items():
                if scenario not in ('rigid_world', 'rigid_world_floor_pick', 'rigid_world_21d', 'rigid_world_21d_synergy', 'follow_entry', 'xa_torso_handoff', 'xa_close_return', 'bag_replay', 'tracking_lag') and key != '/whole_body_velocity_ik/model_contract_json':
                    continue
                if key.startswith(ik_namespace):
                    key = '/torso_permission_test/' + key.split('/', 2)[2]
                client.setParam('/follow_entry_fixture', key, param.value)
            if scenario == 'follow_entry':
                # Exercise the joint-interpolation path with the shared unlock planner disabled.
                client.setParam('/follow_entry_fixture', '/torso_permission_test/unlock_transition_enabled', False)
            # The fixture supplies the ready pose and active owner before testing follow.
            client.setParam('/follow_entry_fixture',
                            '/torso_permission_test/use_controller_startup_arm_pose', False)
            trace = str(Path(tmp) / 'formal-reference.bin')
            fixture_args = [extra[0], trace, *extra[1:]] if scenario == 'rigid_world' else extra
            subprocess.run([binary, model, scenario, *fixture_args], env=env, check=True, timeout=90)
            if scenario == 'rigid_world':
                subprocess.run([str(Path(binary).with_name('rnea_backend_test')), str(package.parents[1]),
                                model, trace], env=env, check=True, timeout=30)
        finally:
            if master.poll() is None:
                os.killpg(master.pid, signal.SIGINT)
            try:
                master.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(master.pid, signal.SIGTERM)
                master.wait(timeout=5)

#!/usr/bin/env python3
"""Real ROS nonfinite final-torque rejection and fresh-environment recovery."""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MUJOCO_GL='egl', COMPETITION_HEADLESS='1')
import json
from pathlib import Path
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'python'))
import rospy
from kuavo_msgs.msg import jointCmd
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.tasks.task1 import prepare
out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=False)
reports = []
with ModelMaster():
    rospy.init_node('calibration_fault_validation', disable_signals=True)
    for attempt in (0, 1):
        with ShutdownGuard(1) as guard, prepare(47, guard) as env:
            env.initialize()
            if attempt == 0:
                command = rospy.wait_for_message('/joint_cmd', jointCmd, timeout=5)
                command.tau = list(command.tau)
                command.tau[0] = float('nan')
                pub = rospy.Publisher('/joint_cmd', jointCmd, queue_size=1)
                try:
                    deadline = time.monotonic() + 3
                    while not env.stop.is_set() and time.monotonic() < deadline:
                        command.header.stamp = rospy.Time.now()
                        pub.publish(command)
                        time.sleep(.02)
                    assert env.stop.is_set() and 'finite' in str(env.error), env.error
                    with env.lock:
                        stopped = env.scene.data.time
                    time.sleep(.2)
                    with env.lock:
                        assert env.scene.data.time == stopped
                    reports.append(dict(error=str(env.error), stopped_simulation_time=stopped,
                                        diagnostics=str(env.run_dir)))
                finally:
                    pub.unregister()
            else:
                import math
                from kuavo_msgs.msg import robotHeadMotionData
                pub = rospy.Publisher('/robot_head_motion_data', robotHeadMotionData, queue_size=1)
                samples = []
                try:
                    env.wait_control(.1)
                    for initial, target in ((25., 24.), (24., 25.)):
                        began = time.monotonic()
                        while time.monotonic()-began < 2.:
                            elapsed = time.monotonic()-began
                            u = min(elapsed/.5, 1.)
                            goal = initial + (target-initial)*(.5-.5*math.cos(math.pi*u))
                            pub.publish(robotHeadMotionData(joint_data=[0., goal]))
                            with env.lock:
                                angle = math.degrees(env.scene.data.qpos[env.scene.head_q])
                            samples.append(dict(target=target, time=elapsed, command=goal, actual=angle))
                            env.wait_control(.01)
                finally:
                    pub.unregister()
                settled = [abs(x['actual']-x['target']) for x in samples if x['time'] >= 1.]
                assert max(settled) <= .1, max(settled)
                (out/'head_response.json').write_text(json.dumps(samples))
                env.before_start()
                env.check()
                reports.append(dict(recovered=True, head_settled_error_deg_max=max(settled), diagnostics=str(env.run_dir)))
assert (Path(reports[0]['diagnostics'])/'failure.npz').exists()
(out / 'report.json').write_text(json.dumps(reports, indent=2))
print('PASS NaN ROS command rejected, physics stopped, next initialization recovered', flush=True)

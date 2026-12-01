"""Run real MPC/WBC Task3 actions and retain physical traces, without production BAGs."""
import os,sys,time,json,subprocess,traceback,hashlib,argparse
os.environ.setdefault("COMPETITION_HEADLESS","1")
os.environ.setdefault("MUJOCO_GL","egl")
from pathlib import Path
import numpy as np,rospy
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.session import Session
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.tasks.task3 import prepare
from kuavo_msgs.msg import jointCmd
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output",type=Path,required=True)
parser.add_argument("--seed",type=int,nargs="+",default=[47])
args=parser.parse_args()
out=args.output;out.mkdir(parents=True,exist_ok=True)
seeds=args.seed
failures=[]
with Session("action-validation",3), ModelMaster():
 rospy.init_node("task3_action_probe",disable_signals=True)
 latest_command=[None]
 command_sub=rospy.Subscriber("/joint_cmd",jointCmd,lambda msg:latest_command.__setitem__(0,msg),queue_size=1,tcp_nodelay=True)
 for seed in seeds:
  folder=out/str(seed);folder.mkdir(exist_ok=True);rows=[];report={"seed":seed,"source_hashes":{name:hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in ("src/robot_competition/scripts/task3_action.py","src/robot_competition/python/robot_competition/tasks/parcels.py","src/robot_competition/launch/biped_control.launch","src/robot_competition/config/torque_control.yaml")}}
  try:
   with ShutdownGuard(3) as guard,prepare(seed,guard,"action") as env:
    report["run_dir"]=str(env.run_dir)
    env.initialize();env.before_start();env.sample(0.)
    with (folder/"action.log").open("w") as log:
     child=guard.add(subprocess.Popen(env.action_command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True),process_group=True)
     began=time.monotonic()
     while True:
      env.check();env.sample(time.monotonic()-began)
      with env.lock:
       s=env.scene;state=s.state()
       rows.append(dict(time=s.elapsed,q=s.data.qpos.tolist(),v=s.data.qvel.tolist(),m=s.data.mocap_pos.tolist(),mq=s.data.mocap_quat.tolist(),state=state,cartesian={k:v.tolist() for k,v in s.cartesian.items()},cartesian_rotation={k:v.tolist() for k,v in s.cartesian_rotation.items()},arm_target=s.targets[s.arm_act].tolist()))
       command=latest_command[0]
       if command is not None:
        rows[-1]['joint_cmd_q']=list(command.joint_q)
        rows[-1]['joint_cmd_v']=list(command.joint_v)
        rows[-1]['joint_cmd_tau']=list(command.tau)
        rows[-1]['joint_cmd_stamp']=command.header.stamp.to_nsec()
       done=s.done
      if done or child.poll() is not None:break
      if time.monotonic()-began>65:raise TimeoutError("action probe wall time")
      time.sleep(.04)
     report.update(env.scene.result(),action_exit=child.poll(),wall_seconds=time.monotonic()-began)
     if report["success"]:
      env.complete()
      deadline=time.monotonic()+1.
      while time.monotonic()<deadline:
       env.check();time.sleep(.04)
      report["action_exit"]=child.poll()
      if child.poll() not in (0,None):report["error"]="action failed despite completed score"
      with env.lock:
       report["settled_state"]=env.scene.state()
       report["settled_qpos"]=env.scene.data.qpos.tolist()
      deadline=time.monotonic()+2.
      while time.monotonic()<deadline:
       env.check();time.sleep(.04)
      with env.lock:
       report["settled_3s_state"]=env.scene.state()
       report["settled_3s_qpos"]=env.scene.data.qpos.tolist()
     else:report["error"]="action exited or timed out before success"
  except Exception:report["error"]=traceback.format_exc()
  (folder/"report.json").write_text(json.dumps(report,indent=2))
  (folder/"trace.json").write_text(json.dumps(rows))
  print(json.dumps({k:v for k,v in report.items() if not k.startswith("settled")}),flush=True)
  if report.get("error") or not report.get("success"):failures.append(seed)
(out/"summary.json").write_text(json.dumps(dict(seeds=seeds,failed_seeds=failures),indent=2))
if failures:raise SystemExit(1)

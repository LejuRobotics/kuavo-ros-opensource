#!/usr/bin/env python3
"""Real Task3 eval controller loss/reset, full scripted round, and next-round hand feedback."""
import contextlib,json,os,signal,subprocess,tempfile,threading,time,traceback
from pathlib import Path
import rospy
from std_srvs.srv import Trigger,TriggerResponse
from kuavo_msgs.msg import robotHandPosition
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.session import Session
from robot_competition.common.score_store import ScoreStore
from robot_competition.common.evaluation import evaluate
from robot_competition.tasks import task3
active=[];checks=[];errors=[];out=Path(tempfile.mkdtemp(prefix='task3-eval-recovery-'))
class Task:
 @staticmethod
 @contextlib.contextmanager
 def prepare(seed,guard,mode='eval'):
  with task3.prepare(seed,guard,mode) as env:
   active.append(env);yield env
def wait(pred,seconds=120):
 end=time.monotonic()+seconds
 while not pred():
  if time.monotonic()>end:raise TimeoutError('eval recovery check')
  time.sleep(.025)
with Session("eval-validation",3), ModelMaster():
 rospy.init_node('task3_eval_recovery',disable_signals=True)
 init=rospy.Service('/simulator/init',Trigger,lambda _:TriggerResponse(True,'client ready'))
 pub=rospy.Publisher('/control_robot_hand_position',robotHandPosition,queue_size=1)
 notifications=[]
 subscriber=rospy.Subscriber('/simulator/success',Bool,lambda msg:notifications.append(msg.data),queue_size=20)
 store=ScoreStore(out/'scores','eval',3)
 def client():
  try:
   rospy.wait_for_service('/simulator/start',timeout=120)
   start=rospy.ServiceProxy('/simulator/start',Trigger);reset=rospy.ServiceProxy('/simulator/reset',Trigger)
   wait(lambda:active and active[0].external_control and subscriber.get_num_connections()>0)
   assert start().success and start().success and store.round==1
   os.killpg(active[0].bridge.process.pid,signal.SIGTERM)
   wait(lambda:not active[0].accept,20)
   wait(lambda:notifications.count(True)==1,5)
   assert store.current['status']=='invalid' and not store.current['success']
   assert not store.records
   assert not start().success
   before=active[0].scene.data.time;time.sleep(.3)
   assert active[0].scene.data.time==before
   assert notifications.count(True)==1
   assert reset().success
   checks.append('controller loss paused physics; one end notification; invalid score; model-client reset survived')
   wait(lambda:len(active)>1 and active[1].external_control)
   time.sleep(.2)
   assert notifications.count(True)==1
   assert start().success and store.round==2
   env=active[1]
   with (out/'scripted-action.log').open('w') as log:
    action=env.guard.add(subprocess.Popen(env.action_command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True),process_group=True)
    wait(lambda:env.scene.done or action.poll() is not None,70)
    assert env.scene.result()['success'],env.scene.result()
    wait(lambda:not env.accept,5)
    wait(lambda:notifications.count(True)==2,5)
    assert not start().success
    assert reset().success
   checks.append('full scripted eval scored 100; completed round rejected new start')
   wait(lambda:len(active)>2 and active[2].external_control and pub.get_num_connections()>0)
   assert store.round==2 and start().success and start().success and store.round==3
   before=rospy.wait_for_message('/dexhand/state',JointState,timeout=2)
   msg=robotHandPosition(left_hand_position=[25],right_hand_position=[25])
   for _ in range(12):msg.header.stamp=rospy.Time.now();pub.publish(msg);time.sleep(.05)
   after=rospy.wait_for_message('/dexhand/state',JointState,timeout=2)
   assert max(abs(a-b) for a,b in zip(before.position,after.position))>5
   msg=robotHandPosition(left_hand_position=[50,100,50,50,50,50],
                        right_hand_position=[50,100,50,50,50,50])
   for _ in range(12):msg.header.stamp=rospy.Time.now();pub.publish(msg);time.sleep(.05)
   accepted=rospy.wait_for_message('/dexhand/commanded_position',JointState,timeout=2)
   expected=[50,100,26,26,26,26,50,100,26,26,26,26]
   assert len(accepted.position)==12 and all(abs(a-b)<1 for a,b in zip(accepted.position,expected)),accepted.position
   def worker_failure():
    raise RuntimeError('injected camera worker failure')
   active[2].run_thread(worker_failure)
   wait(lambda:notifications.count(True)==3,5)
   assert not start().success and store.current['status']=='invalid'
   assert len(store.records)==1 and store.average['valid_rounds']==1
   time.sleep(.3)
   assert notifications.count(True)==3 and len(active)==3
   assert reset().success
   checks.append('third round hand commands executed; injected worker fault notified once; final-round reset accepted')
  except Exception:
   errors.append(traceback.format_exc());rospy.signal_shutdown('recovery test failed')
 th=threading.Thread(target=client);th.start()
 try:
  with (out/'eval.log').open('w') as log:evaluate(Task,3,store,log,seeds=[47,48,49],count=3)
 finally:th.join(timeout=8);init.shutdown();pub.unregister();subscriber.unregister()
 report=dict(checks=checks,errors=errors,notifications=notifications,valid_rounds=store.average["valid_rounds"],output=str(out))
 (out/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
 if errors or len(checks)!=3:raise RuntimeError('eval recovery not passed')

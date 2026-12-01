#!/usr/bin/env python3
"""Physical single-transfer retry test; suppress the first close command, never move the parcel."""
import os,sys,time,json,subprocess,tempfile
from pathlib import Path
if '--actor' in sys.argv:
    source=(Path(__file__).resolve().parents[1]/'scripts/task3_action.py').read_text()
    namespace={}
    exec(compile(source[:source.index('while latest is None')],str(Path(__file__)), 'exec'),namespace)
    publish=namespace['hand'].publish
    fault={'until':None}
    def inject(msg):
        from kuavo_msgs.msg import robotHandPosition
        if fault['until'] is None and msg.left_hand_position[0]>60:
            fault['until']=time.monotonic()+2.
        if fault['until'] is not None and time.monotonic()<fault['until']:
            msg=robotHandPosition(header=msg.header,left_hand_position=list(namespace['BODY_OPEN']['l']),
                                 right_hand_position=list(msg.right_hand_position))
        publish(msg)
    namespace['hand'].publish=inject
    while namespace['latest'] is None:namespace['rate'].sleep()
    i=max(range(3),key=lambda k:namespace['center'](k)[0])
    # This test has one transfer; reserve zero future transfers in the retry budget.
    namespace['transfer']('l',i,namespace['SCAN']+[-.035,0,.065],0)
    namespace['wait'](.4)
    assert namespace['latest']['scanner_parcel']==i
    assert fault['until'] is not None
    print('physical retry reached scanner',flush=True)
    raise SystemExit(0)

import rospy
from robot_competition.common.model_master import ModelMaster
from robot_competition.common.lifecycle import ShutdownGuard
from robot_competition.tasks.task3 import prepare
out=Path(tempfile.mkdtemp(prefix='task3-grasp-retry-'));report={}
try:
 with ModelMaster():
  rospy.init_node('task3_retry_probe',disable_signals=True)
  with ShutdownGuard(3) as guard,prepare(47,guard,'action') as env:
   env.initialize();env.before_start();env.sample(0.)
   with (out/'action.log').open('w') as log:
    child=guard.add(subprocess.Popen([sys.executable,__file__,'--actor'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True),process_group=True)
    end=time.monotonic()+30
    while child.poll() is None:
     env.check()
     if time.monotonic()>end:raise TimeoutError('single-transfer retry')
     time.sleep(.05)
   content=(out/'action.log').read_text()
   assert child.returncode==0 and '重新定位并重试抓取' in content,content
   report=dict(passed=True,elapsed=env.scene.elapsed,scan_events=int(env.scene.events[:,1].sum()),
               output=str(out))
finally:
 (out/'report.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report),flush=True)

#!/usr/bin/env python3
"""Drop only the recording compatibility stream once; --real must replace that BAG."""
import json,os,runpy,sys
from pathlib import Path
from robot_competition.tasks.torque_bridge import TorqueBridge
root=Path(sys.argv[1]).resolve()
if (root/'task3').exists():raise RuntimeError("Use a new isolated validation directory")
os.environ['COMPETITION_COLLECT_ROOT']=str(root)
original=TorqueBridge.publish_hand_target
owner=None;dropped=0
def interrupted(self,stamp,values):
 global owner,dropped
 if owner is None and self.scene.running:owner=self
 if self is owner and 10.<self.scene.elapsed<11.:
  dropped+=1
  return
 return original(self,stamp,values)
TorqueBridge.publish_hand_target=interrupted
sys.argv=['competition_entry.py','task','3','--collect','1','--real','--headless','--seed','47']
try:
 runpy.run_path(str(Path(__file__).resolve().parents[1]/'scripts/competition_entry.py'),run_name='__main__')
except SystemExit as e:
 if e.code not in (0,None):raise
mapping=json.loads((root/'task3/bag_seeds.json').read_text())
assert dropped>0 and mapping=={'task3_001.bag':48},(dropped,mapping)
assert len(list((root/'task3').glob('*.bag')))==1
assert not list((root/'task3').glob('.*partial*'))
print(json.dumps(dict(dropped_publications=dropped,mapping=mapping,passed=True)),flush=True)

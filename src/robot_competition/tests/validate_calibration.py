import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MUJOCO_GL='egl',COMPETITION_HEADLESS='1')
import sys,json,gc,subprocess,time,traceback
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
import live_mpc_wbc as live
out=Path(sys.argv[1] if len(sys.argv)>1 else '.competition/calibration-classified120')
out.mkdir(exist_ok=False)
selection=json.loads(subprocess.check_output([sys.executable,str(Path(__file__).with_name('select_scene_seeds.py'))],text=True))
(out/'classification.json').write_text(json.dumps(selection,indent=2))
cases={c['seed']:c for group in selection['groups'].values() for c in group}
seeds=[seed for group in selection['selection'].values() for seed in group]
assert len(seeds)==len(set(seeds))==16
summary=[]
def resources():
 status=Path('/proc/self/status').read_text().splitlines()
 import shutil
 gpu = None
 if shutil.which('nvidia-smi'):
  query = subprocess.run(['nvidia-smi','--query-gpu=memory.used','--format=csv,noheader,nounits'],capture_output=True,text=True)
  if query.returncode == 0:
   gpu = [int(x) for x in query.stdout.split()]
 return dict(gpu_total_used_mib=gpu, rss_kb=int(next(x for x in status if x.startswith('VmRSS:')).split()[1]),
             threads=len(list(Path('/proc/self/task').iterdir())),
             file_descriptors=len(list(Path('/proc/self/fd').iterdir())))

print('CLASSIFICATION',json.dumps({k:selection[k] for k in ('seed_start','seed_count','selection','geometry_population','geometry_coverage')}),flush=True)
with live.ModelMaster():
 live.rospy.init_node('calibration_classified_validation',disable_signals=True)
 for index,seed in enumerate(seeds,1):
  warnings=[]
  def warning(message):
   warnings.append(message)
   print('MUJOCO WARNING:',message,flush=True)
  print('CASE START',index,'of',len(seeds),'seed',seed,'class',cases[seed]['color_class'],'geometry',cases[seed]['geometry'],flush=True)
  live.mujoco.set_mju_user_warning(warning)
  error=None
  began=time.monotonic()
  try:
   live.run(seed,0,out/('seed-'+str(seed)),external_policy=True)
   assert not warnings,warnings
  except Exception:
   error=traceback.format_exc()
   print(error,flush=True)
  finally:
   live.mujoco.set_mju_user_warning(None)
   path=out/('seed-'+str(seed))/'report.json'
   report=json.loads(path.read_text()) if path.exists() else {'seed':seed}
   gc.collect()
   report.update(resources_after_round=resources(),mujoco_warnings=warnings,validation_error=error,classification=cases[seed],
                 validation_wall_seconds=time.monotonic()-began)
   path.parent.mkdir(exist_ok=True)
   path.write_text(json.dumps(report,indent=2))
   summary.append(report)
   (out/'summary.json').write_text(json.dumps(summary,indent=2))
  print('CASE END',index,'seed',seed,'score',report.get('result',{}).get('total'),
        'elapsed',report.get('result',{}).get('elapsed'),'warnings',len(warnings),'passed',error is None,flush=True)
  gc.collect()
failed=[r['seed'] for r in summary if r['validation_error']]
assert not failed,failed
print('PASS all 16 classified live runs',flush=True)

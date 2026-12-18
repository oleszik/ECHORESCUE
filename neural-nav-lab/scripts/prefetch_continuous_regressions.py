"""Optional parallel earlier-family regression workers; exact identities + locks.

The main campaign still checks every regression gate in its normal order.
"""
import os,json,time,subprocess,concurrent.futures
from pathlib import Path
R=Path('runs/continuous_v9');PY=str(Path('.venv/bin/python').absolute())
while True:
 try:
  stage=json.loads((R/'campaign_status.json').read_text())['stage']
  if stage=='regression':break
  if stage in ['error','development_gate_failed','regression_gate_failed','cpu_gate_failed','native_gate_failed','passed_cpu_and_native_continuous_gates']:raise SystemExit('No pending regressions: '+stage)
 except FileNotFoundError:pass
 time.sleep(5)
def run(item):
 profile,seed=item;e=os.environ.copy();e['PYTHONPATH']=str(Path.cwd())+':'+e.get('PYTHONPATH','');e['OMP_NUM_THREADS']='1'
 with (R/f'prefetch_{profile}.log').open('a') as h:subprocess.run([PY,'scripts/regress_continuous.py','--profile',profile,'--model','models/planner_ppo_v9/model.zip','--seed',str(seed),'--out',str(R/f'{profile}_regression.json')],env=e,stdout=h,stderr=subprocess.STDOUT,check=True)
 print(profile,'complete',flush=True)
with concurrent.futures.ThreadPoolExecutor(3) as pool:list(pool.map(run,[('v6',15200000000),('v7',15300000000),('v8',15400000000)]))

"""Optional parallel earlier-family regression workers; exact identities + locks.

The main campaign still checks every regression gate in its normal order.
"""
import os,json,time,subprocess,concurrent.futures
from pathlib import Path
R=Path('runs/outage_v10');PY=str(Path('.venv/bin/python').absolute())
while True:
 try:
  stage=json.loads((R/'campaign_status.json').read_text())['stage']
  if stage=='regression':break
  if stage in ['error','development_gate_failed','regression_gate_failed','cpu_gate_failed','native_gate_failed','passed_cpu_and_native_outage_gates']:raise SystemExit('No pending regressions: '+stage)
 except FileNotFoundError:pass
 time.sleep(5)
def run(item):
 profile,seed=item;e=os.environ.copy();e['PYTHONPATH']=str(Path.cwd())+':'+e.get('PYTHONPATH','');e['OMP_NUM_THREADS']='1'
 with (R/f'prefetch_{profile}.log').open('a') as h:subprocess.run([PY,'scripts/regress_outage.py','--profile',profile,'--model','models/planner_ppo_v10/model.zip','--seed',str(seed),'--out',str(R/f'{profile}_regression.json')],env=e,stdout=h,stderr=subprocess.STDOUT,check=True)
 print(profile,'complete',flush=True)
with concurrent.futures.ThreadPoolExecutor(4) as pool:list(pool.map(run,[('v6',17200000000),('v7',17300000000),('v8',17400000000),('v9',17500000000)]))

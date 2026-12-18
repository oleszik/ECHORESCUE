"""Local evaluation progress; no policy training or parameter updates."""
import json,time
from pathlib import Path
from torch.utils.tensorboard import SummaryWriter
r=Path('runs/simulation_release_1');w=SummaryWriter(str(r/'progress'));last=None
try:
 while True:
  cpu=[];native=[]
  try:
   for p in r.glob('cpu_*.json'):cpu+=json.loads(p.read_text())['rows']
   for p in r.glob('native_*/results.json'):native+=json.loads(p.read_text())
  except (FileNotFoundError,json.JSONDecodeError):time.sleep(2);continue
  state=(len(cpu),sum(x['success'] for x in cpu),sum(x['collision'] for x in cpu),len(native),sum(x['success'] for x in native),sum(x['collision'] for x in native))
  if state!=last:
   for tag,value in zip(['cpu_completed','cpu_goals','cpu_collisions','native_completed','native_goals','native_collisions'],state):w.add_scalar('release/'+tag,value,len(cpu)+len(native))
   w.flush();print(state,flush=True);last=state
  if len(cpu)==560 and len(native)==80:break
  time.sleep(15)
finally:w.close()

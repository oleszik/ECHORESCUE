"""Local TensorBoard progress for expanded qualification, not PPO training."""
import json,time
from pathlib import Path
from torch.utils.tensorboard import SummaryWriter
r=Path('runs/v14_expanded');w=SummaryWriter(str(r/'progress'));deadline=time.monotonic()+7200;last=None
try:
 while time.monotonic()<deadline:
  cpu=[];native=[]
  try:
   for p in r.glob('*_regression.json'):cpu+=json.loads(p.read_text())['rows']
   for p in r.glob('native_*/results.json'):native+=json.loads(p.read_text())
  except (FileNotFoundError,json.JSONDecodeError):time.sleep(2);continue
  state=(len(cpu),sum(x['success'] for x in cpu),sum(x['collision'] for x in cpu),len(native),sum(x['success'] for x in native),sum(x['collision'] for x in native))
  if state!=last:
   for tag,value in zip(['cpu_completed','cpu_goals','cpu_collisions','native_completed','native_goals','native_collisions'],state):w.add_scalar('qualification/'+tag,value,len(cpu)+len(native))
   w.flush();print(state,flush=True);last=state
  if len(cpu)==470 and len(native)==60:break
  time.sleep(15)
finally:w.close()

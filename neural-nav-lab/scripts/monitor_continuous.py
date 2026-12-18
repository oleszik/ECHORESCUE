"""Read-only CPU/native qualification progress for TensorBoard."""
import time,json,argparse
from pathlib import Path
from tensorboard.summary.writer.event_file_writer import EventFileWriter
from tensorboard.compat.proto.event_pb2 import Event
from tensorboard.compat.proto.summary_pb2 import Summary
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--root',default='runs/continuous_v9');a=p.parse_args()
root=Path(a.root);writer=EventFileWriter(str(root/'native_progress'));last=None

def summary(rows,total):
    return dict(completed=len(rows),goals=sum(x['success'] for x in rows),collisions=sum(x['collision'] for x in rows),remaining=total-len(rows))

try:
 while True:
  native=[];cpu=[]
  for pattern,target in [('final_native_*/results.json',native),('final_cpu_*.json',cpu)]:
   for path in root.glob(pattern):
    try:
     data=json.loads(path.read_text());target.extend(data['rows'] if isinstance(data,dict) else data)
    except (FileNotFoundError,json.JSONDecodeError):pass
  counts=(len(cpu),len(native))
  if counts!=last:
   stats=dict(cpu=summary(cpu,600),native=summary(native,60))
   atomic_json(root/'native_progress.json',dict(time=time.time(),**stats))
   for backend in ['cpu','native']:
    writer.add_event(Event(wall_time=time.time(),step=stats[backend]['completed'],summary=Summary(value=[Summary.Value(tag=backend+'_qualification/'+key,simple_value=float(value)) for key,value in stats[backend].items()])))
   writer.flush();last=counts;print(stats,flush=True)
  if len(native)>=60:break
  try:
   if json.loads((root/'campaign_status.json').read_text())['stage'] in ['error','qualified','native_gate_failed','cpu_gate_failed','static_regression_gate_failed','development_gate_failed','regression_gate_failed','passed_cpu_and_native_continuous_gates']:break
  except (FileNotFoundError,json.JSONDecodeError):pass
  time.sleep(5)
finally:writer.close()

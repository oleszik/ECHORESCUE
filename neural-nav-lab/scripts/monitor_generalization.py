"""Live qualification progress in TensorBoard without influencing flight control."""
import time,json
from pathlib import Path
from tensorboard.summary.writer.event_file_writer import EventFileWriter
from tensorboard.compat.proto.event_pb2 import Event
from tensorboard.compat.proto.summary_pb2 import Summary
from echorescue_nav.training import atomic_json
root=Path('runs/generalization_v4');writer=EventFileWriter(str(root/'native_progress'));last=-1
try:
 while True:
  rows=[]
  for p in root.glob('final_native_*/results.json'):
   try:rows+=json.loads(p.read_text())
   except json.JSONDecodeError:pass
  n=len(rows)
  if n!=last:
   goals=sum(x['success'] for x in rows);collisions=sum(x['collision'] for x in rows)
   stats=dict(completed=n,goals=goals,collisions=collisions,remaining=100-n)
   atomic_json(root/'native_progress.json',dict(time=time.time(),**stats))
   writer.add_event(Event(wall_time=time.time(),step=n,summary=Summary(value=[Summary.Value(tag='native_qualification/'+k,simple_value=float(v)) for k,v in stats.items()])))
   writer.flush();last=n;print(stats,flush=True)
  if n>=100:break
  try:
   if json.loads((root/'campaign_status.json').read_text())['stage']=='error':break
  except (FileNotFoundError,json.JSONDecodeError):pass
  time.sleep(5)
finally:writer.close()

"""Attach a read-only mission viewer without editing the frozen runner."""
import argparse,json,os,runpy,signal,subprocess,sys,time
from pathlib import Path
from echorescue_nav.mission_gui import MissionViewer
from echorescue_nav.training import atomic_json

def main():
 p=argparse.ArgumentParser(add_help=False);p.add_argument('--output',type=Path,required=True);p.add_argument('--telemetry',type=Path);p.add_argument('--backend',choices=['native'],default='native');p.add_argument('--count',type=int,default=1);p.add_argument('--beacon',choices=['present','absent'],default='present');a,_=p.parse_known_args()
 if a.count!=1 or '--resume' in sys.argv:p.error('The live viewer runs one fresh mission at a time')
 viewer=MissionViewer(a.output/'gazebo-view',a.telemetry or a.output)
 from echorescue_nav.mission_audit import verify_frozen
 verify_frozen();protocol=json.loads(Path('experiments/search_return_2/protocol.json').read_text());import hashlib
 for n,h in protocol['source_sha256'].items():
  if hashlib.sha256(Path(n).read_bytes()).hexdigest()!=h:raise ValueError('Frozen mission source changed: '+n)
 original_signal=signal.signal(signal.SIGINT,viewer._signal);original_argv=sys.argv[:];code=1
 try:
  subprocess.Popen=viewer.popen;arguments=original_argv[1:]
  if '--backend' not in arguments:arguments=arguments+['--backend','native']
  sys.argv=['scripts/room_exploration_mission.py',*arguments]
  try:runpy.run_path('scripts/room_exploration_mission.py',run_name='__main__')
  except SystemExit as result:code=result.code or 0
  except KeyboardInterrupt:
   code=130
   data=viewer.latest()
   if data and data.get('state')!='completed':data.update(state='cancelled',error='Gazebo window closed or simulation stopped',updated_at=time.time());atomic_json(viewer.telemetry/'latest.json',data)
  finally:subprocess.Popen=viewer.original_popen;sys.argv=original_argv
  if code==0:viewer.inspection()
 finally:
  viewer.in_runner=False;viewer.cleanup();signal.signal(signal.SIGINT,original_signal)
 return code
if __name__=='__main__':raise SystemExit(main())

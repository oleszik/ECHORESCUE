"""Additional live UI/physics validation, kept separate from cold holdouts."""
import json,time,shutil
from pathlib import Path
from echorescue_nav.training import atomic_json
r=Path('results/planner_v10_live');deadline=time.monotonic()+300;modes=set();overlay=None
while time.monotonic()<deadline:
 try:
  nav=json.loads((r/'flight_view.json').read_text());a=json.loads((r/'cutaway_audit.json').read_text());modes.add(nav.get('recovery_mode',''))
  if a['hidden_boundaries']==5 and a['still_visible']==0 and a['overlay_ready'] and nav.get('lidar_body') and nav.get('route'):
   overlay=dict(a,lidar_hits=len(nav['lidar_body']),route_points=len(nav['route']));p=r/'perception-view.png'
   if p.exists():shutil.copy2(p,'results/outage-v10-live.png')
  es=[json.loads(p.read_text()) for p in sorted(r.glob('episode_*.json'))][:2];audits=[json.loads(p.read_text()) for p in sorted(r.glob('cutaway_episode_*.json'))][:3]
  if len(es)==2 and len(audits)==3 and overlay and {'normal','stale','reacquire','ramp'}<=modes:
   assert all(e['success'] and not e['collision'] and e['hidden_blind_turns']>=1 and e['nonzero_stale_commands']==0 and e['recovery_trace_audit']['passed'] for e in es)
   assert all(a['hidden_boundaries']==5 and a['still_visible']==0 for a in audits)
   keys=['episode','success','collision','steps','max_completed_stale_s','hidden_blind_turns','post_actor_track_delay_s','recovery_release_delay_s','recovery_trace_audit']
   out=dict(scope='Additional GUI validation, separate from cold qualification',episodes=[{k:e[k] for k in keys} for e in es],restart_audits=audits,observed_modes=sorted(modes),active_overlay=overlay);atomic_json('results/outage-v10-live-verification.json',out);print(json.dumps(out,indent=2));break
 except (FileNotFoundError,json.JSONDecodeError):pass
 time.sleep(1)
else:raise TimeoutError('Two successful audited live replays and health modes not observed')

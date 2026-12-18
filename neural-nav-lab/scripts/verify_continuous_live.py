"""Observe extra GUI replays; evidence stays separate from cold qualification."""
import time,json,shutil
from pathlib import Path
from echorescue_nav.training import atomic_json
r=Path('results/planner_v9_live');deadline=time.monotonic()+300;overlay=None;phases=set()
while time.monotonic()<deadline:
 try:
  nav=json.loads((r/'flight_view.json').read_text());audit=json.loads((r/'cutaway_audit.json').read_text())
  if 'SURVEY HOLD' in nav.get('family',''):phases.add('survey_hold')
  if 'NAVIGATING' in nav.get('family',''):phases.add('navigate')
  if audit['hidden_boundaries']==5 and audit['still_visible']==0 and audit['overlay_ready'] and nav.get('lidar_body') and nav.get('route'):
   overlay=dict(audit,live_lidar_hits=len(nav['lidar_body']),planned_route_points=len(nav['route']),trail_points=len(nav['trail']))
   screenshot=r/'perception-view.png'
   if screenshot.exists():shutil.copy2(screenshot,'results/continuous-v9-live.png')
  episodes=[json.loads(p.read_text()) for p in sorted(r.glob('episode_*.json'))][:2]
  audits=[json.loads(p.read_text()) for p in sorted(r.glob('cutaway_episode_*.json'))][:3]
  if len(episodes)==2 and len(audits)==3 and overlay and phases=={'navigate'}:
   assert all(x['success'] and not x['collision'] and x['completed_reocclusions']>=1 and x['tracked_reocclusions']>=1 and x['track_reacquisitions']>=1 and x['max_completed_reocclusion_s']>=1 and x['gap_drone_displacement_m']>=.5 and x['post_gap_visible_reversals']>=1 for x in episodes)
   assert all(x['hidden_boundaries']==5 and x['still_visible']==0 for x in audits)
   out=dict(scope='Additional live GUI validation, separate from qualification',episodes=[{k:x[k] for k in ['episode','success','collision','steps','completed_reocclusions','tracked_reocclusions','track_reacquisitions','max_completed_reocclusion_s','max_track_reacquisition_delay_s','gap_drone_displacement_m','visible_rapid_reversals','post_gap_visible_reversals']} for x in episodes],restart_audits=audits,active_overlay_audit=overlay,observed_phases=sorted(phases));atomic_json('results/continuous-v9-live-verification.json',out);print(json.dumps(out,indent=2));break
 except (FileNotFoundError,json.JSONDecodeError):pass
 time.sleep(1)
else:raise TimeoutError('Two verified live replays and persistent cutaway not observed')

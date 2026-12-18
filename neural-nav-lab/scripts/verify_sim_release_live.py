"""Additional release GUI/cutaway replay evidence, outside the cold cohort."""
import json,time,shutil
from pathlib import Path
from echorescue_nav.training import atomic_json
r=Path('results/simulation_release_live');deadline=time.monotonic()+420;seen_emergency=False;overlay=None
while time.monotonic()<deadline:
    try:
        nav=json.loads((r/'flight_view.json').read_text());a=json.loads((r/'cutaway_audit.json').read_text());seen_emergency|='EMERGENCY' in nav.get('family','')
        if a['hidden_boundaries']==5 and a['still_visible']==0 and a['overlay_ready'] and nav.get('lidar_body') and nav.get('route'):
            overlay=dict(a,lidar_hits=len(nav['lidar_body']),route_points=len(nav['route']));p=r/'perception-view.png'
            if p.exists():shutil.copy2(p,'results/simulation-release-1-live.png')
        es=[json.loads(p.read_text()) for p in sorted(r.glob('episode_*.json'))][:2];aa=[json.loads(p.read_text()) for p in sorted(r.glob('cutaway_episode_*.json'))][:3]
        if len(es)==2 and len(aa)==3 and overlay:
            assert all(e['success'] and not e['collision'] and e['recovery_trace_audit']['passed'] for e in es)
            assert all(a['hidden_boundaries']==5 and a['still_visible']==0 for a in aa)
            keys=['episode','success','collision','steps','min_dynamic_clearance','recovery_trace_audit'];out=dict(scope='Additional GUI replays, not cold qualification',episodes=[{k:e[k] for k in keys} for e in es],restart_audits=aa,emergency_label_observed=seen_emergency,active_overlay=overlay);atomic_json('results/simulation-release-1-live-verification.json',out);print(json.dumps(out));break
    except (FileNotFoundError,json.JSONDecodeError):pass
    time.sleep(1)
else:raise TimeoutError('Two audited replay goals and persistent room cutaway were not observed')

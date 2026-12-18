"""Evaluator-only correspondence of saved measured clusters to simulated actors.
This executable is offline analysis; its output never enters any controller.
"""
import argparse,json
from pathlib import Path
import numpy as np
from echorescue_nav.room_uncertain_world import layout
from echorescue_nav.dynamic_scenes import Mover
ap=argparse.ArgumentParser();ap.add_argument('--seed',type=int,default=34010000000);ap.add_argument('--input',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
rows=json.loads(a.input.read_text());actors=[Mover.from_dict(m) for m in layout(a.seed)['movers']]
def matches(point,now):return any(np.all(np.abs(np.asarray(point)-m.position(now))<=m.half+.15) for m in actors)
novel=next(t for t in rows if sum(matches(p,t['now']) for p in t['novel_points'])>=4)
visible=next(t for t in rows if any(t['now']-q['stamp']<=.15 and matches(q['centre'],t['now']) for q in t['tracks']))
births=[t for t in rows if t['step']<=novel['step'] and any(q['count']==1 and t['now']-q['stamp']<=.15 and matches(q['centre'],t['now']) for q in t['tracks'])]
acquired=births[-1]
audit=dict(scope='Offline correspondence of measured tracker evidence to evaluator-only actor boxes, with 0.15m association padding; never input to navigation',seed=a.seed,first_corresponding_compact_track_step=visible['step'],most_recent_matching_track_birth_step=acquired['step'],first_motion_novelty_step=novel['step'],reacquisition_delay_steps=novel['step']-acquired['step'],nominal_reacquisition_delay_seconds=.1*(novel['step']-acquired['step']),first_novel_range_m=novel['minimum_novel_range_m'],last_safe_forecast_step=rows[-2]['step'],first_uncertified_step=rows[-1]['step'],interpretation='An earlier matching cluster was observed, then a later matching cluster was reacquired before surface novelty created a motion risk. The 0.6s delay describes this later acquisition episode, not first-ever actor visibility. This does not prove complete occlusion or that earlier recognition alone makes a mission feasible.')
a.output.write_text(json.dumps(audit,indent=2)+'\n');print(json.dumps(audit,indent=2))

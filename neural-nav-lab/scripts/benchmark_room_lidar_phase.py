"""Offline paired ray-cast sampling benchmark; no controller/model promotion."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import directions,raycast,room_boxes


def shifted_rays(phase):
    rays=directions(128,13);angle=phase*2*np.pi/128;c,s=np.cos(angle),np.sin(angle)
    return rays@np.array([[c,-s,0],[s,c,0],[0,0,1.]]).T


def sequence(velocity,width,phases):
    origin=np.array([4.,5.,2.]);static=np.concatenate([room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]]])]);rows=[]
    for t,phase in zip([0.,.1,.2,.3],phases):
        y=5.+velocity*t;actor=np.array([[6.935,y-width/2,1.9],[6.965,y+width/2,2.1]])
        rays=shifted_rays(phase);nominal=raycast(origin,rays,static);measured=raycast(origin,rays,np.concatenate([static,actor[None]]))
        indices=np.flatnonzero(measured<nominal-.001)
        rows.append(dict(stamp=t,phase=phase,actor_rays=len(indices),closest_foreground_residual_m=None if not len(indices) else float((measured-nominal)[indices].min())))
    return rows


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--count',type=int,default=512);p.add_argument('--seed',type=int,default=2026120402);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output directory')
    a.output.mkdir(parents=True);rng=np.random.default_rng(a.seed);rows=[]
    for i in range(a.count):
        speed=float(rng.uniform(.05,.65)*rng.choice([-1,1]));width=float(rng.uniform(.01,.04));baseline=sequence(speed,width,[0.,0.,0.,0.]);candidate=sequence(speed,width,[0.,.25,.5,.75]);b=any(r['actor_rays'] for r in baseline[1:]);c=any(r['actor_rays'] for r in candidate[1:]);rows.append(dict(case=i,velocity_m_s=speed,width_m=width,baseline_reacquired=b,candidate_reacquired=c,baseline=baseline,candidate=candidate))
    counts=dict(cases=len(rows),baseline_reacquired=sum(r['baseline_reacquired'] for r in rows),candidate_reacquired=sum(r['candidate_reacquired'] for r in rows),candidate_only=sum(r['candidate_reacquired'] and not r['baseline_reacquired'] for r in rows),baseline_only=sum(r['baseline_reacquired'] and not r['candidate_reacquired'] for r in rows),neither=sum(not r['candidate_reacquired'] and not r['baseline_reacquired'] for r in rows))
    result=dict(scope='Clean ray geometry only, fixed observer, nonpenetrating moving thin obstacle; post-source reacquisition within .3s. Same 1664 rays/frame, no range noise or dropout, not a safety/mission qualification.',seed=a.seed,source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['scripts/benchmark_room_lidar_phase.py','echorescue_nav/geometry.py']},summary=counts,alias_example=dict(velocity_m_s=.4,width_m=.02,baseline=sequence(.4,.02,[0.,0.,0.,0.]),candidate=sequence(.4,.02,[0.,.25,.5,.75])),cases=rows,model_promoted=False)
    (a.output/'results.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(counts));print(json.dumps(result['alias_example']))
if __name__=='__main__':main()

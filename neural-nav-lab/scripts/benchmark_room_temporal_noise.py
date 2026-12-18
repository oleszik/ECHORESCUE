"""Paired Monte Carlo residuals plus physically ray-cast alias counterexample.
Evaluator labels never enter the classifier. No flight/retirement integration.
"""
import argparse,hashlib,json
from pathlib import Path
from dataclasses import asdict
import numpy as np
from scipy.stats import beta
from echorescue_nav.room_temporal_noise import classify,strict_support
from echorescue_nav.geometry import directions,raycast,room_boxes,swept_collision


def interval(k,n):
    return [0. if k==0 else float(beta.ppf(.025,k,n-k+1)),1. if k==n else float(beta.ppf(.975,k+1,n-k))]


def evaluate_matrix(kind,n,rng):
    # Reuse the same noise draws across paired static/actor scenarios.
    noise=rng.normal(0,.025,(n,4,9))+rng.normal(0,.008,(n,4,1))
    matrix=noise.copy();active=kind!='static';visible=np.zeros((4,9),bool)
    if kind=='foreground_50cm':visible[:]=True;matrix[visible[None].repeat(n,0)]-=.50
    elif kind=='foreground_15cm':visible[:]=True;matrix-=.15
    elif kind=='foreground_8cm':visible[:]=True;matrix-=.08
    elif kind=='mixed_one_ray_8cm':visible[:,4]=True;matrix[:,:,4]-=.08
    elif kind=='intermittent_one_ray_8cm':visible[[0,3],4]=True;matrix[:,[0,3],4]-=.08
    elif kind=='occluded_after_source_8cm':visible[0,4]=True;matrix[:,0,4]-=.08
    elif kind=='static_dropout':active=False;missing=rng.random((n,3,9))<.04;matrix[:,1:][missing]=np.nan
    elif kind!='static':raise ValueError(kind)
    baseline=np.array([strict_support(x[0]) for x in matrix]);decisions=[classify(x,[0,.1,.2,.3],0.,retained=True) for x in matrix];supported=np.array([d.supported for d in decisions]);extra=supported&~baseline
    errors=supported if active else ~supported;original_errors=baseline if active else ~baseline
    return dict(case=kind,sequences=n,evaluator_actor_active=active,source_actor_rays=int(visible[0].sum()),latest_actor_rays=int(visible[-1].sum()),baseline_errors=int(original_errors.sum()),candidate_errors=int(errors.sum()),baseline_error_rate=float(original_errors.mean()),candidate_error_rate=float(errors.mean()),candidate_error_95pct_interval=interval(int(errors.sum()),n),additional_retirements=int(extra.sum()),additional_actor_retirements=int(extra.sum()) if active else 0,reasons={name:sum(d.reason==name for d in decisions) for name in sorted(set(d.reason for d in decisions))})


def ray_alias():
    origin=np.array([4.,5.,2.]);rays=directions(128,13);static=np.concatenate([room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]]])])
    # An unmodelled thin moving obstacle, separated from the surveyed wall.
    actor0=np.array([[6.935,4.99,1.9],[6.965,5.01,2.1]])
    selected=np.flatnonzero((rays[:,0]>.98)&(np.abs(rays[:,2])<.18)&(np.abs(np.arctan2(rays[:,1],rays[:,0]))<=.05))
    nominal=raycast(origin,rays,static);rows=[];boxes=[]
    for t in [0.,.1,.2,.3]:
        actor=actor0+np.array([0.,.4*t,0.]);boxes.append(actor.tolist())
        if swept_collision(actor.mean(0),actor.mean(0),static,0.):raise AssertionError('Actor centre intersects static world')
        if np.any(np.all((actor[1]>static[:,0])&(actor[0]<static[:,1]),axis=1)):raise AssertionError('Actor solid intersects static map')
        actual=raycast(origin,rays,np.concatenate([static,actor[None]]));rows.append((actual-nominal)[selected])
    window=np.array(rows);decision=classify(window,[0,.1,.2,.3],0.,retained=True)
    # Identical observations can be produced by source-frame range errors in
    # an empty scene. This is an existence counterexample, not a likelihood.
    return dict(scope='Nonpenetrating moving thin obstacle, .4 m/s, between 128-column beams after source. Existence counterexample; not an estimate of occurrence probability.',actor_boxes=boxes,actor_dimensions_m=(actor0[1]-actor0[0]).tolist(),ray_indices=selected.tolist(),source_patch_points=len(selected),residual_window_m=window.tolist(),baseline_supported=strict_support(window[0]),candidate=asdict(decision),actor_present_in_every_frame=True,source_foreground_rays=int(np.count_nonzero(window[0]<-.06)),latest_foreground_rays=int(np.count_nonzero(window[-1]<-.06)))


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--count',type=int,default=10000);p.add_argument('--seed',type=int,default=2026120401);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output directory')
    a.output.mkdir(parents=True)
    files=['echorescue_nav/room_temporal_noise.py','scripts/benchmark_room_temporal_noise.py','echorescue_nav/geometry.py']
    identity=dict(scope='Diagnostic-only residual classifier; no runtime safety integration',source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in files},seed=a.seed,count=a.count,noise_range_sigma_m=.025,noise_common_frame_sigma_m=.008,stamps=[0,.1,.2,.3],future_dropout_probability=.04)
    (a.output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')
    cases=[evaluate_matrix(k,a.count,np.random.default_rng(a.seed)) for k in ['static','static_dropout','foreground_50cm','foreground_15cm','foreground_8cm','mixed_one_ray_8cm','intermittent_one_ray_8cm','occluded_after_source_8cm']]
    alias=ray_alias();unsafe=sum(c['additional_actor_retirements'] for c in cases if c['evaluator_actor_active'])
    result=dict(identity=identity,cases=cases,ray_cast_counterexample=alias,additional_actor_retirements=unsafe,passed_for_runtime_integration=bool(unsafe==0 and not alias['candidate']['supported']),model_promoted=False)
    (a.output/'results.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ['identity','cases','ray_cast_counterexample']}));print(json.dumps(cases));print(json.dumps(alias))
    return 0 if result['passed_for_runtime_integration'] else 1
if __name__=='__main__':raise SystemExit(main())

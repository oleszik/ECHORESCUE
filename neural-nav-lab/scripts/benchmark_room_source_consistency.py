"""Source-shape controls and evaluator-known body containment, offline only."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import directions,raycast,room_boxes
from echorescue_nav.room_source_consistency import fit_source,verify_exclusion,propagate_cover


def contained(point,cells):return cells is not None and any(np.all(point>=np.array(c[0])-1e-8)&np.all(point<=np.array(c[1])+1e-8) for c in cells)


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--seed',type=int,default=2026120501);p.add_argument('--random-cases',type=int,default=12);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output directory')
    a.output.mkdir(parents=True);files=['echorescue_nav/room_source_consistency.py','scripts/benchmark_room_source_consistency.py','echorescue_nav/geometry.py'];identity=dict(seed=a.seed,random_cases=a.random_cases,source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in files},scope='Fixed-template source controls, not a flight qualification. Evaluator actual centres never enter the fitter; unknown shapes remain unresolved.');(a.output/'identity.json').write_text(json.dumps(identity,indent=2)+'\n')
    rng=np.random.default_rng(a.seed);origin=np.array([4.,5.,2.]);rays=directions(128,13);static=np.concatenate([room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]]])]);nominal=raycast(origin,rays,static);rows=[]
    controls=[('static_wall',None,np.array([6.5,5.,2.]),static),('visible_large',np.array([.25,.25,1.3]),np.array([6.5,5.,2.]),static),('thin_alias_source',np.array([.015,.01,.1]),np.array([6.95,5.,2.]),static),('later_occluded_large',np.array([.25,.25,1.3]),np.array([6.5,6.6,2.]),np.concatenate([static,np.array([[[5.4,4.4,0.],[5.6,5.6,4.]]])]))]
    for name,actual_half,centre,scene in controls:
        background=raycast(origin,rays,scene);observed=background if actual_half is None else raycast(origin,rays,np.concatenate([scene,np.array([[centre-actual_half,centre+actual_half]])]))
        indices=np.flatnonzero(observed<background-.001) if actual_half is not None else np.array([int(np.argmax(rays[:,0]))])
        if not len(indices):raise AssertionError('Positive source not observed')
        models=[]
        for template,half in [('lab_occupant',np.array([.25,.25,1.3])),('thin_obstacle',np.array([.015,.01,.1]))]:
            fit=fit_source(origin,rays,observed,indices,scene,half,max_nodes=1000,min_cell=.05,enumerate_cover=True);verified=verify_exclusion(fit,origin,rays,observed,indices,scene,half) if fit['model_excluded'] else None
            current=centre.copy();elapsed=.3
            if name=='thin_alias_source':current[1]+=.12
            if name=='later_occluded_large':current[1]=5.;elapsed=4.
            cover=propagate_cover(fit,elapsed)
            truth_preserved=None if actual_half is None or not np.array_equal(actual_half,half) else contained(current,cover)
            models.append(dict(template=template,status=fit['status'],excluded=fit['model_excluded'],verified=verified,witness=fit['source_witness'],surviving_cells=len(fit.get('surviving_centre_cells',[])),evaluator_body_preserved=truth_preserved,elapsed_s=elapsed))
        rows.append(dict(case=name,source_returns=len(indices),models=models))
    random=[]
    for i in range(a.random_cases):
        half=np.array([.25,.25,1.3]) if i%2==0 else np.array([.015,.01,.1]);centre=np.array([rng.uniform(6.3,6.7),5.,2.]);true=raycast(origin,rays,np.concatenate([static,np.array([[centre-half,centre+half]])]));measured=np.clip(true+rng.uniform(-.025,.025,len(rays)),0,10);measured[rng.random(len(rays))<.04]=10
        source=np.flatnonzero((true<nominal-.001)&(measured>.1)&(measured<9.9));bias=rng.uniform(-.04,.04,3)
        if not len(source):random.append(dict(case=i,status='no_valid_source_return',evaluated=False));continue
        fit=fit_source(origin+bias,rays,measured,source,static,half,max_nodes=300,min_cell=.08,enumerate_cover=True);cover=propagate_cover(fit,.3);moved=centre+np.array([0.,.12,0.]);inside=None if cover is None else contained(moved,cover)
        random.append(dict(case=i,evaluated=True,half=half.tolist(),status=fit['status'],excluded=fit['model_excluded'],propagated_truth_preserved=inside))
    regressions=sum(m['evaluator_body_preserved'] is False for r in rows for m in r['models'])+sum(r.get('excluded',False) or r.get('propagated_truth_preserved') is False for r in random)
    result=dict(identity=identity,controls=rows,random_cases=random,false_exclusions_or_lost_body_positions=regressions,passed=bool(regressions==0 and all(m['verified'] is True for r in rows for m in r['models'] if m['excluded'])),runtime_retirement_allowed=False)
    (a.output/'results.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
    return 0 if result['passed'] else 1
if __name__=='__main__':raise SystemExit(main())

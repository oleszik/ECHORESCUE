"""Check shape-shadow bounds against sampled exact moving-box clearances.
Translations may cross solids: this intentionally tests a larger motion family,
not physical flights. Truth is evaluator-only; source fitting uses scan data.
"""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import directions,raycast,room_boxes
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_source_consistency import fit_source
from echorescue_nav.room_source_shadow import hull_from_fit,build_shadow


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--seed',type=int,default=2026120503);p.add_argument('--samples',type=int,default=10000);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    rng=np.random.default_rng(a.seed);origin=np.array([4.,5.,2.]);centre=np.array([6.5,5.,2.]);rays=directions(128,13);static=np.concatenate([room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]]])]);background=raycast(origin,rays,static);rows=[]
    for name,half in [('lab_occupant',np.array([.25,.25,1.3])),('thin_obstacle',np.array([.015,.01,.1]))]:
        measured=raycast(origin,rays,np.concatenate([static,np.array([[centre-half,centre+half]])]));indices=np.flatnonzero(measured<background-.001);fit=fit_source(origin,rays,measured,indices,static,half,max_nodes=1000,min_cell=.05,enumerate_cover=True)
        if fit['model_excluded'] or not fit.get('surviving_centre_cells'):raise AssertionError('Positive source incorrectly excluded')
        bias=rng.uniform(-.04,.04,3);body=hull_from_fit(fit,0.,bias,name);q=Risk(centre,np.maximum(half,.5),np.zeros(3),0.,True,False);f=MotionForecast([4.,5.,2.],.2,np.empty((0,3)),[q],[],3.,.8)
        position=rng.uniform([0,0,0],[10,10,4],(a.samples,3));future=rng.uniform(0,2.4,a.samples);direction=rng.normal(size=(a.samples,3));direction/=np.linalg.norm(direction,axis=1)[:,None];velocity=direction*rng.uniform(0,.8,(a.samples,1));pose_error=rng.uniform(-.06,.06,(a.samples,3));actual=centre+bias+pose_error+velocity*(.2+future)[:,None]
        delta=np.abs(position-actual)-half;truth=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)
        for loss in ['inherited_floor','preserve_source_geometry']:
            shadow=build_shadow(f,{0:[body]},declared_library=True,loss_policy=loss,provisional=[q]);normal=shadow.source_bounds(position,future);lost=shadow.after_detection_loss().source_bounds(position,future)
            rows.append(dict(template=name,loss_policy=loss,samples=a.samples,normal_lower_bound_violations=int(np.count_nonzero(normal>truth+1e-8)),loss_lower_bound_violations=int(np.count_nonzero(lost>truth+1e-8)),loss_became_less_conservative=int(np.count_nonzero(lost>normal+1e-8))))
    result=dict(scope=__doc__,seed=a.seed,source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/room_source_shadow.py','scripts/benchmark_room_source_shadow_bounds.py','echorescue_nav/room_source_consistency.py']},cases=rows,passed=all(not any(r[k] for k in ['normal_lower_bound_violations','loss_lower_bound_violations','loss_became_less_conservative']) for r in rows),runtime_integration=False)
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
    return 0 if result['passed'] else 1
if __name__=='__main__':main()

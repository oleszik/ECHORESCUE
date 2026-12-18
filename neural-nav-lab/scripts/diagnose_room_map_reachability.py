"""Optimistic endpoint bound, offline only; never selects flight commands."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_map_forecast import MapForecast
from echorescue_nav.room_admission_forecast import AdmissionForecast


def endpoint_box(position,velocity,cap,acceleration):
    endpoints=[]
    for sign in [-1.,1.]:
        p=np.array(position,float,copy=True);v=np.array(velocity,float,copy=True)
        for step in range(24):
            target=np.full(3,sign*cap*1.5) if step<12 else np.zeros(3)
            v+=np.clip((target-v)/.35,-acceleration,acceleration)*.1;p+=v*.1
        endpoints.append(p)
    return np.maximum(endpoints[0],0.),np.minimum(endpoints[1],[10.,10.,4.])


def diagnose(row,pitch=.08):
    d=row['diagnostic_records'][-1];f=d['forecast'];velocity=np.array(d['inputs']['velocity']);position=np.array(f['position'])
    risks=[Risk(np.array(q['centre']),np.array(q['half']),np.array(q['velocity']),q['stamp'],q['uncertain'],q['retained']) for q in f['tracks']]
    args=(position,f['now'],np.array(f['points']).reshape(-1,3),risks,[(h['stamp'],np.array(h['points'])) for h in f['hazards']],f['acceleration'],f['unknown_speed'])
    forecast=MapForecast(*args,np.array(f['map_boxes'])) if f['map_boxes'] else MotionForecast(*args)
    engine=AdmissionForecast(forecast)
    # Dynamics are monotone in each command component. Relax the spherical
    # command cap to its enclosing cube, saturate each component for the first
    # 12 steps, then honor the required 6+6 zero-command braking steps. The
    # resulting endpoints enclose every admissible programme at 2.4 seconds.
    lo,hi=endpoint_box(position,velocity,d['cap'],f['acceleration'])
    axes=[np.linspace(a,b,int(np.ceil((b-a)/pitch))+1) for a,b in zip(lo,hi)];spacing=np.array([max(np.diff(a),default=0.) for a in axes]);cover=float(np.linalg.norm(spacing)/2.)
    grid=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1).reshape(-1,3);best=-np.inf;point=None
    for start in range(0,len(grid),8192):
        block=grid[start:start+8192];a,b=engine.bounds(block,2.4);bounds=np.minimum(a,b);i=int(np.argmax(bounds))
        if bounds[i]>best:best=float(bounds[i]);point=block[i].tolist()
    upper=best+cover
    return dict(seed=row['seed'],steps=row['steps'],anchor=d['anchor'],outer_box=[lo.tolist(),hi.tolist()],grid_points=len(grid),grid_spacing=spacing.tolist(),lipschitz_cover_m=cover,best_sample_bound_m=best,best_sample=point,optimistic_endpoint_upper_bound_m=upper,new_refuge_threshold_m=1.,new_refuge_impossible_even_in_outer_box=bool(upper<1.),scope='Offline optimistic 2.4s endpoint reserve bound; no runtime truth or commands; failure to prove impossibility is not a feasible route')


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--pitch',type=float,default=.08);a=p.parse_args()
    if not np.isfinite(a.pitch) or not .01<=a.pitch<=.2:raise ValueError('Pitch must be between .01 and .2 m')
    rows=json.loads(a.results.read_text());out=dict(input_sha256=hashlib.sha256(a.results.read_bytes()).hexdigest(),analyses=[diagnose(r,a.pitch) for r in rows]);a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out))
if __name__=='__main__':main()

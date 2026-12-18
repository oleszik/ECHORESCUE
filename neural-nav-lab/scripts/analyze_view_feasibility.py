"""Optimistic, Lipschitz-covered endpoint bounds over saved measured risks.

Static points, raw hazards, path constraints and vertical restrictions are
omitted. Thus a bound below the required reserve proves model infeasibility;
a higher bound is inconclusive. This is not a physical-world safety theorem.
"""
import argparse,json
from pathlib import Path
import numpy as np
from scripts.diagnose_room_view import diagnose

def bound(record,anchor_radius=None,spacing=.025):
    position=np.array(record['position']);velocity=np.array(record['velocity']);cap=record['cap']
    reach=2.4*np.maximum(np.abs(velocity[:2]),1.5*cap)
    lo=np.maximum(0.,position[:2]-reach);hi=np.minimum(10.,position[:2]+reach)
    if anchor_radius is not None:
        anchor=np.array(record['anchor'])[:2];lo=np.maximum(lo,anchor-anchor_radius);hi=np.minimum(hi,anchor+anchor_radius)
    if np.any(hi<lo):return dict(upper_bound_m=float('-inf'),cells=0)
    counts=np.maximum(1,np.ceil((hi-lo)/spacing).astype(int));width=(hi-lo)/counts
    axes=[lo[i]+(np.arange(counts[i])+.5)*width[i] for i in [0,1]]
    x,y=np.meshgrid(*axes,indexing='ij');points=np.c_[x.ravel(),y.ravel()]
    value=np.minimum(np.minimum(points,10.-points).min(1),2.)
    for q in record['tracks']:
        # Detection-loss model: zero velocity, uncertain, enlarged half-size,
        # stamp shifted back by 0.1 s. The reserve must cover future 2.4 s.
        duration=record['now']-q['stamp']+.1+2.4
        delta=np.abs(points-np.array(q['centre'])[:2])-np.maximum(q['half'][:2],[.5,.5])-record['unknown_speed']*duration
        signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)
        value=np.minimum(value,signed)
    radius=float(np.linalg.norm(width)/2)
    return dict(upper_bound_m=float(value.max()+radius+1e-10),sampled_maximum_m=float(value.max()),cell_cover_radius_m=radius,cells=len(points),reachable_lo=lo.tolist(),reachable_hi=hi.tolist())

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('folders',type=Path,nargs='+');ap.add_argument('--output',type=Path,required=True);ap.add_argument('--refine',action='store_true');a=ap.parse_args();cases=[]
    for folder in a.folders:
        row=json.loads((folder/'mission-results.json').read_text())[0]
        for t in row['control_trace']:
            record=t.get('measured_forecast')
            if record is None:continue
            new=bound(record)
            if a.refine and 1.<=new['upper_bound_m']<1.05:new=bound(record,spacing=.005)
            # At terminal speed <=.15 m/s, six .1-s zero-input advances travel
            # <.035 m; admission's .30-m terminal-anchor region expands to .335.
            radius=.335 if record['acceleration']>=.15/.35 else .39
            returns=None if record['anchor'] is None else bound(record,radius)
            if a.refine and returns is not None and .65<=returns['upper_bound_m']<.70:returns=bound(record,radius,.005)
            proof=new['upper_bound_m']<1. and (returns is None or returns['upper_bound_m']<.65)
            d=diagnose(record)
            case=dict(folder=str(folder),seed=row['seed'],step=t['step'],terminal_failure=t['step']==row['steps'],new_refuge=new,return_refuge=returns,model_infeasible_proved=proof,sampled_admissible_programmes=d['admissible_model_programmes'],sampled_best=d['best'])
            cases.append(case);print(json.dumps({k:v for k,v in case.items() if k!='sampled_best'}),flush=True)
    a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(dict(scope='Offline measured-model diagnostic with optimistic Lipschitz endpoint bounds and 1152 counterfactual pulse programmes; not physical qualification',cases=cases),indent=2)+'\n')

"""Offline search over saved measured forecasts; not a physical test."""
import argparse,json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_admission_forecast import AdmissionForecast

def diagnose(record):
    f=MotionForecast(record['position'],record['now'],np.array(record['points']).reshape(-1,3),[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in record['tracks']],[(t,np.array(p)) for t,p in record['hazards']],record['acceleration'],record['unknown_speed'])
    engine=AdmissionForecast(f);cap=record['cap'];velocity=np.array(record['velocity']);anchor=record['anchor']
    plans=[];spec=[]
    for speed in [min(.12,cap),min(.25,cap),cap]:
        for duration in range(1,13):
            for angle in np.arange(32)*np.pi/16:
                plan=np.zeros((18,3));plan[:duration]=speed*np.array([np.cos(angle),np.sin(angle),0.]);plans.append(plan);spec.append(dict(speed=speed,prefix_steps=duration,angle_rad=float(angle)))
    plans=np.array(plans);result=engine.evaluate(plans,velocity);reserve=engine.extension_bounds(result);error=np.full(len(plans),np.inf) if anchor is None else np.linalg.norm(result.positions[:,-1]-anchor,axis=1)
    valid=engine.valid(result,plans,cap)&((reserve>=1.)|((error<=.30)&(reserve>=.65)))
    if record['reserve_retreat'] and anchor is not None:valid&=plans[:,0]@(np.array(anchor)-f.position)>=-1e-10
    best=int(np.argmax(np.where(valid,reserve,-np.inf))) if valid.any() else None
    return dict(scope='Offline measured-model counterfactual; ignores planner observed-space filter; not evidence of physical completion',programmes=len(plans),admissible_model_programmes=int(valid.sum()),anchor=anchor,maximum_reserve_m=float(reserve.max()),best=None if best is None else dict(**spec[best],reserve_m=float(reserve[best]),timed_bound_m=float(result.minimum[best]),endpoint=result.positions[best,-1].tolist(),programme=plans[best].tolist()))

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('folder',type=Path);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    row=json.loads((a.folder/'mission-results.json').read_text())[0]
    result=dict(source=str(a.folder),seed=row['seed'],frames=[dict(step=t['step'],**diagnose(t['measured_forecast'])) for t in row['control_trace'] if t.get('measured_forecast') is not None])
    a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({**result,'frames':[{k:v for k,v in f.items() if k!='best'}|dict(best_summary=None if f['best'] is None else {k:v for k,v in f['best'].items() if k!='programme'}) for f in result['frames']]},indent=2))

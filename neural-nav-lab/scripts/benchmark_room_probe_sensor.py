"""Paired noisy/delayed scan benchmark conditional on an owned source patch.
Actor geometry and true hit labels are used only by the sensor/evaluator.
"""
import argparse,hashlib,json
from pathlib import Path
from types import SimpleNamespace
from time import perf_counter
import numpy as np
from echorescue_nav.geometry import raycast,room_boxes
from echorescue_nav.robust_sensing import SensorPipeline
from echorescue_nav.room_probe_sensor import BASE_RAYS,ProbePipeline,ProbeAttention


def run(case,seed):
    p=np.array([4.,5.,2.]);rotation=np.eye(3);static=np.concatenate([room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]]])]);nominal=raycast(p,BASE_RAYS,static)
    source_ids=np.flatnonzero((BASE_RAYS[:,0]>.98)&(np.abs(BASE_RAYS[:,2])<.18)&(np.abs(np.arctan2(BASE_RAYS[:,1],BASE_RAYS[:,0]))<=.05))
    b=SensorPipeline(seed,3);c=ProbePipeline(seed,3);attention=ProbeAttention();hint=None;labels={};seen=set();rows=[];b_any=False;c_any=False;b_warning=False;c_warning=False;prefix_exact=0;timings=[]
    previous=None
    for step in range(4):
        stamp=step*.1;bp=b.estimate(p,stamp);cp=c.estimate(p,stamp);np.testing.assert_array_equal(bp,cp)
        age=0. if previous is None else stamp-previous.stamp
        start=perf_counter();extra,choice=attention.choose(stamp,cp,rotation,[] if hint is None else [hint],age);attention_seconds=perf_counter()-start
        y=5.+case['velocity_m_s']*stamp;w=case['width_m'];actor=np.array([[6.935,y-w/2,1.9],[6.965,y+w/2,2.1]]);boxes=np.concatenate([static,actor[None]])
        raw=raycast(p,BASE_RAYS,boxes);start=perf_counter();eraw=raycast(p,extra,boxes) if len(extra) else np.empty(0);extra_cast_seconds=perf_counter()-start
        enominal=raycast(p,extra,static) if len(extra) else np.empty(0);labels[stamp]=dict(actor=np.r_[raw<nominal-.001,eraw<enominal-.001],nominal=np.r_[nominal,enominal])
        start=perf_counter();bf=b.scan(stamp,bp,BASE_RAYS,raw,rotation,np.zeros(3));baseline_seconds=perf_counter()-start
        start=perf_counter();cf=c.scan(stamp,cp,np.vstack((BASE_RAYS,extra)),np.r_[raw,eraw],rotation,np.zeros(3));fusion_seconds=perf_counter()-start
        same=bf.stamp==cf.stamp and np.array_equal(bf.rays,cf.rays[:len(BASE_RAYS)]) and np.array_equal(bf.ranges,cf.ranges[:len(BASE_RAYS)]) and b.rng.bit_generator.state==c.rng.bit_generator.state
        prefix_exact+=int(same);previous=cf
        if hint is None:
            valid=source_ids[(cf.ranges[source_ids]>.1)&(cf.ranges[source_ids]<9.9)]
            if len(valid)>=4:
                points=cf.position+cf.offset+cf.rays[valid]*cf.ranges[valid,None]
                hint=SimpleNamespace(centre=np.median(points,axis=0),stamp=cf.stamp,uncertain=True)
        bv=cv=bw=cw=False
        if cf.stamp>0 and cf.stamp not in seen:
            seen.add(cf.stamp);truth=labels[cf.stamp];valid=np.isfinite(cf.ranges)&(cf.ranges>.1)&(cf.ranges<9.9);hit=truth['actor']&valid;warn=hit&(cf.ranges<truth['nominal']-.06)
            bv=bool(hit[:len(BASE_RAYS)].any());cv=bool(hit.any());bw=bool(warn[:len(BASE_RAYS)].any());cw=bool(warn.any());b_any|=bv;c_any|=cv;b_warning|=bw;c_warning|=cw
        timings.append(dict(attention=attention_seconds,extra_ray_cast=extra_cast_seconds,baseline_pipeline=baseline_seconds,fusion_pipeline=fusion_seconds))
        rows.append(dict(stamp=stamp,available_frame_stamp=cf.stamp,age_s=stamp-cf.stamp,ray_count=len(cf.ranges),new_scan_probes=len(extra),choice=choice,baseline_prefix_exact=bool(same),baseline_valid_actor_return=bv,augmented_valid_actor_return=cv,baseline_foreground_warning=bw,augmented_foreground_warning=cw))
    return dict(case=case['case'],seed=seed,velocity_m_s=case['velocity_m_s'],width_m=case['width_m'],baseline_valid_reobservation=b_any,augmented_valid_reobservation=c_any,baseline_measured_foreground_warning=b_warning,augmented_measured_foreground_warning=c_warning,prefix_exact=prefix_exact,frames=rows,timings=timings,source_hint_available=hint is not None)


def main():
    p=argparse.ArgumentParser();p.add_argument('--paired-results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--seed',type=int,default=2026120404);p.add_argument('--count',type=int,default=512);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output directory')
    a.output.mkdir(parents=True);original=json.loads(a.paired_results.read_text());rows=[run(case,a.seed+i) for i,case in enumerate(original['cases'][:a.count])]
    summary=dict(cases=len(rows),scans=len(rows)*4,exact_baseline_prefix_scans=sum(r['prefix_exact'] for r in rows),baseline_valid_reobservations=sum(r['baseline_valid_reobservation'] for r in rows),augmented_valid_reobservations=sum(r['augmented_valid_reobservation'] for r in rows),baseline_foreground_warnings=sum(r['baseline_measured_foreground_warning'] for r in rows),augmented_foreground_warnings=sum(r['augmented_measured_foreground_warning'] for r in rows),raw_sampling_regressions=sum(r['baseline_valid_reobservation'] and not r['augmented_valid_reobservation'] for r in rows),warning_regressions=sum(r['baseline_measured_foreground_warning'] and not r['augmented_measured_foreground_warning'] for r in rows),source_hints=sum(r['source_hint_available'] for r in rows))
    timings={name:dict(median_ms=float(np.median(values))*1000,p95_ms=float(np.quantile(values,.95))*1000,max_ms=float(max(values))*1000) for name in ['attention','extra_ray_cast','baseline_pipeline','fusion_pipeline'] for values in [[t[name] for r in rows for t in r['timings']]]}
    files=['echorescue_nav/room_probe_sensor.py','scripts/benchmark_room_probe_sensor.py','echorescue_nav/robust_sensing.py','echorescue_nav/geometry.py']
    result=dict(scope='Noisy/delayed sensor benchmark conditional on a supplied measured nine-ray source patch; fixed observer and forward ROI; evaluator true-hit labels never enter attention. Warnings use evaluator nominal ranges, not an end-to-end guard decision. No flight/coverage qualification.',source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in files},paired_input_sha256=hashlib.sha256(a.paired_results.read_bytes()).hexdigest(),seed=a.seed,summary=summary,timing_components=timings,cases=rows,model_promoted=False)
    (a.output/'results.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(summary));print(json.dumps(timings))
if __name__=='__main__':main()

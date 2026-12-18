"""Selected-source shadow admission; no commands are executed or models changed."""
import argparse,copy,hashlib,json
from pathlib import Path
from collections import deque
from types import SimpleNamespace
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_interval_safety import MappedShield
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_source_consistency import fit_source,verify_exclusion
from echorescue_nav.room_source_shadow import hull_from_fit,provisional_indices,build_shadow,SourceShadowAdmission


class MeasuredBank:
    def __init__(self):self.points=deque(maxlen=64)
    def observe(self,engine,position):
        if engine.refuge_bounds(position)[0]>=1. and (not self.points or np.linalg.norm(position-self.points[-1])>.10):self.points.append(position.copy())
        if not self.points:return None,False
        points=np.array(self.points);distance=np.linalg.norm(points-position,axis=1);reserve=engine.refuge_bounds(points);valid=(distance<=1.)&(reserve>=.65)
        if not valid.any():return None,False
        protected=valid&(reserve>=1.);score=-distance if protected.any() else reserve-.2*distance;score[~(protected if protected.any() else valid)]=-np.inf;i=int(np.argmax(score))
        return points[i].copy(),bool(distance[i]>.35 or reserve[i]<.9)


def load_sources(row,analysis,prior):
    cached={};records=row['visibility_records']
    for item in analysis['sources']:
        if 'models' not in item:continue
        key=(float(item['source_stamp']),tuple(item['centre']));proof=None;raw=None
        for d in records:
            for q in d['hypotheses']:
                if (q['stamp'],tuple(q['centre']))==key:proof=q['source_proof'];break
            if proof is not None:break
        if proof is None or proof['map_sha256']!=prior.sha256:raise ValueError('Missing original owned source proof')
        for d in records:
            candidate=d['inputs']['frame']
            if abs(candidate['stamp']-key[0])<1e-8:raw=candidate;break
        if raw is None:raise ValueError('Source full scan unavailable')
        from analyze_room_source_consistency import owned_indices
        indices=owned_indices(proof,raw)
        if indices is None or indices.tolist()!=item['owned_source_indices']:raise ValueError('Original source ownership mismatch')
        if {m['template'] for m in item['models']}!={'lab_occupant','thin_obstacle'}:raise ValueError('Unexpected template library')
        fits=[];origin=np.array(proof['source_origin']);rays=np.array(raw['rays']);ranges=np.array(raw['ranges'])
        for m in item['models']:
            half=[.25,.25,1.3] if m['template']=='lab_occupant' else [.015,.01,.1]
            fit=fit_source(origin,rays,ranges,indices,prior.boxes,half,max_nodes=4000,min_cell=.04,enumerate_cover=True)
            if fit!=m['fit']:raise ValueError('Source cover does not reproduce')
            if fit['model_excluded'] and not verify_exclusion(fit,origin,rays,ranges,indices,prior.boxes,half):raise ValueError('Invalid source exclusion certificate')
            fits.append((m['template'],fit))
        cached[key]=fits
    return cached


def evaluate_pack(guard,engine,forecast,bank,position,velocity,recorded,previous):
    anchor,retreat=bank.observe(engine,position);proxy=copy.copy(guard);proxy.engine=engine;proxy.forecast=forecast;proxy.anchor=anchor;proxy.reserve_retreat=retreat
    plans,_=proxy.candidate_programs(recorded[0],velocity);prefix=[recorded,np.zeros((18,3))]
    if previous is not None:prefix.append(np.vstack((previous[1:],np.zeros((1,3)))))
    plans=np.concatenate([np.array(prefix),plans]);assert len(plans)<=88
    result=engine.evaluate(plans,velocity);valid,reserve,error,kind=proxy.admission(result,plans);valid=proxy.reserve_mask(valid,plans)
    return dict(recorded_admitted=bool(valid[0]),recorded_minimum_m=float(result.minimum[0]),recorded_normal_m=float(result.normal_minimum[0]),recorded_loss_m=float(result.loss_minimum[0]),recorded_extension_m=float(reserve[0]),candidate_programmes=len(plans),admissible_candidates=int(valid.sum()),best_candidate_extension_m=float(reserve.max()),anchor=None if anchor is None else anchor.tolist(),measured_refuges=len(bank.points)),anchor


def replay(row,analysis,prior):
    sources=load_sources(row,analysis,prior);owner=SimpleNamespace(prediction_acceleration=3.,proposed_control_plan=None);guard=MappedShield(owner,prior);modes=['general_unknown','library_inherited_loss','library_preserved_evidence'];banks={m:MeasuredBank() for m in modes};observed=[];records=[];previous=None;baseline_matches=0
    for d in row['visibility_records']:
        data=d['inputs'];raw=data['frame'];owner.frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in raw.items()});owner.estimated_pos=np.array(data['position']);owner.sensor_age=data['age'];owner.prediction_acceleration=data['acceleration'];velocity=np.array(data['velocity']);guard.observe(velocity);f=guard.forecast;observed.append(owner.estimated_pos.copy())
        if f is None:raise ValueError('Unavailable baseline forecast')
        baseline=guard.engine.evaluate(np.array(d['selected_plan']),velocity);valid,reserve,_,_=guard.admission(baseline,np.array(d['selected_plan'])[None]);valid=guard.reserve_mask(valid,np.array(d['selected_plan'])[None]);matches=bool(valid[0])==d['certified'] and abs(float(reserve[0])-d['terminal_bound'])<=1e-8
        if not matches:raise ValueError('Frozen admission replay mismatch')
        baseline_matches+=1;replacements={};selected=[];indices=provisional_indices(f,guard.provisional_hypotheses)
        if guard.map_observation.ready:
            for index,q in zip(indices,guard.provisional_hypotheses):
                key=(float(q.stamp),tuple(float(v) for v in q.centre));fits=sources.get(key)
                if fits is None:continue
                if any(fit['status']=='scan_map_compatibility_unresolved' for _,fit in fits):continue
                bodies=[]
                for name,fit in fits:
                    body=hull_from_fit(fit,q.stamp,guard.map_observation.bias,name)
                    if body is not None:bodies.append(body)
                # An empty library or missing cover is an anomaly, not absence.
                if bodies:replacements[index]=bodies;selected.append(dict(stamp=q.stamp,centre=q.centre.tolist(),templates=[b.template for b in bodies]))
        results={}
        for mode in modes:
            shadow=build_shadow(f,replacements,declared_library=mode!='general_unknown',loss_policy='inherited_floor' if mode!='library_preserved_evidence' else 'preserve_source_geometry',provisional=guard.provisional_hypotheses)
            engine=SourceShadowAdmission(shadow);r,anchor=evaluate_pack(guard,engine,shadow,banks[mode],owner.estimated_pos,velocity,np.array(d['selected_plan']),previous)
            if anchor is not None and not any(np.linalg.norm(anchor-p)<=1e-8 for p in observed):raise AssertionError('Invented refuge')
            results[mode]=r
        if results['general_unknown']['recorded_admitted']!=d['certified']:raise ValueError('General-mode bank replay changed admission')
        records.append(dict(control_number=d['control_number'],selected_sources=selected,mode_results=results))
        previous=np.array(d['selected_plan']) if d['certified'] else None
    summary={m:dict(recorded_admitted=sum(r['mode_results'][m]['recorded_admitted'] for r in records),states_with_candidate=sum(r['mode_results'][m]['admissible_candidates']>0 for r in records),terminal=records[-1]['mode_results'][m]) for m in modes}
    return dict(seed=row['seed'],snapshots=len(records),original_admissions_reproduced=baseline_matches,substituted_source_snapshots=sum(bool(r['selected_sources']) for r in records),summary=summary,records=records)


def main():
    p=argparse.ArgumentParser();p.add_argument('--capture',type=Path,required=True);p.add_argument('--source-analysis',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    source=json.loads(a.source_analysis.read_text());capture_hash=hashlib.sha256(a.capture.read_bytes()).hexdigest()
    if source['input_sha256']!=capture_hash:raise ValueError('Source analysis belongs to a different capture')
    if any(hashlib.sha256(Path(n).read_bytes()).hexdigest()!=h for n,h in source['source_sha256'].items()):raise ValueError('Source-analysis implementation changed')
    rows=json.loads(a.capture.read_text());results=[replay(row,next(x for x in source['analyses'] if x['seed']==row['seed']),load_manifest(a.maps,a.maps_sha256,row['seed'])) for row in rows]
    out=dict(scope='Offline retrospective selected-source replay, not an executed policy. Conditional library covers only two fixed body templates; unknown mode stays original. Proof availability treated optimistically; no real-time/mission qualification.',capture_sha256=capture_hash,source_analysis_sha256=hashlib.sha256(a.source_analysis.read_bytes()).hexdigest(),runtime_integration=False,analyses=results)
    a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps([{k:v for k,v in r.items() if k!='records'} for r in results]))
if __name__=='__main__':main()

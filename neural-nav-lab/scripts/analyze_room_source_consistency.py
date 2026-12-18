"""Fit owned original source scans, not nearby replacement patches."""
import argparse,hashlib,json
from pathlib import Path
from time import perf_counter
import numpy as np
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_source_consistency import fit_source,verify_exclusion,propagate_cover


def owned_indices(proof,raw):
    rays=np.array(raw['rays']);ranges=np.array(raw['ranges']);result=[]
    for ray,distance in zip(proof['source_rays'],proof['source_ranges']):
        matches=np.flatnonzero((np.linalg.norm(rays-ray,axis=1)<1e-9)&(np.abs(ranges-distance)<1e-9))
        matches=[int(x) for x in matches if x not in result]
        if not matches:return None
        result.append(matches[0])
    return np.array(result,int)


def analyze(row,prior,max_nodes):
    records=row['visibility_records'];unique={}
    for d in records:
        for q in d['hypotheses']:
            if not q['retained'] and d['control_number']!=len(records):continue
            proof=q['source_proof']
            if proof is not None:unique.setdefault((proof['source_stamp'],tuple(q['centre'])),(q,proof,[]))[2].append((d['control_number'],d['inputs']['frame']['stamp']+d['inputs']['age']))
    results=[]
    for (stamp,_),(q,proof,occurrences) in unique.items():
        source=None;indices=None
        for d in records:
            raw=d['inputs']['frame']
            if abs(raw['stamp']-stamp)>1e-8:continue
            found=owned_indices(proof,raw)
            if found is not None:source=raw;indices=found;break
        if source is None:
            results.append(dict(source_stamp=stamp,status='original_full_scan_unavailable'));continue
        origin=np.array(proof['source_origin']);rays=np.array(source['rays']);ranges=np.array(source['ranges']);models=[]
        for name,half in [('lab_occupant',[.25,.25,1.3]),('thin_obstacle',[.015,.01,.1])]:
            start=perf_counter();fit=fit_source(origin,rays,ranges,indices,prior.boxes,half,max_nodes=max_nodes,min_cell=.04,enumerate_cover=True);elapsed=perf_counter()-start
            verified=verify_exclusion(fit,origin,rays,ranges,indices,prior.boxes,half) if fit['model_excluded'] else None
            current=max(now for _,now in occurrences);cover=propagate_cover(fit,current-stamp)
            models.append(dict(template=name,compute_seconds=elapsed,proof_verified=verified,fit=fit,latest_occurrence_time=current,propagated_speed_bound_m_s=.8,propagated_centre_cells=cover))
        results.append(dict(source_stamp=stamp,centre=q['centre'],owned_source_indices=indices.tolist(),original_point_count=len(indices),occurrences=[x[0] for x in occurrences],models=models,unknown_shape_excluded=False,runtime_retirement_allowed=False))
    return dict(seed=row['seed'],unique_owned_sources=len(results),fixed_template_exclusions=sum(m['fit']['model_excluded'] for r in results for m in r.get('models',[])),verified_exclusions=sum(m['proof_verified'] is True for r in results for m in r.get('models',[])),source_explanations=sum(m['fit']['source_witness'] is not None for r in results for m in r.get('models',[])),sources=results)


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--max-nodes',type=int,default=4000);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    rows=json.loads(a.results.read_text());out=dict(scope='Offline fixed-template source feasibility; unknown shapes remain unresolved; no risk retirement or navigation qualification',source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/room_source_consistency.py','scripts/analyze_room_source_consistency.py']},input_sha256=hashlib.sha256(a.results.read_bytes()).hexdigest(),analyses=[analyze(r,load_manifest(a.maps,a.maps_sha256,r['seed']),a.max_nodes) for r in rows]);a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps([{k:v for k,v in x.items() if k!='sources'} for x in out['analyses']]))
    for x in out['analyses']:
        for source in x['sources']:
            print(json.dumps(dict(stamp=source['source_stamp'],models=[dict(name=m['template'],status=m['fit']['status'],excluded=m['fit']['model_excluded'],verified=m['proof_verified'],nodes=m['fit']['nodes'],survivors=len(m['fit'].get('surviving_centre_cells',[])),witness=m['fit']['source_witness'] is not None) for m in source.get('models',[])])))
if __name__=='__main__':main()

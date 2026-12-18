"""Causal score replay; hindsight source ROI is used only to score its timing."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_raw_caution import find_cue
from echorescue_nav.room_temporal_caution import TemporalCaution
from benchmark_room_temporal_caution import CONFIGS


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    onset=json.loads((a.results/'summary.json').read_text());analyses=[]
    for name in ['comparison','blocker']:
        path=a.results/name/'mission-results.json';row=json.loads(path.read_text())[0]
        records=row['anchor_reachability_records'];prior=load_manifest(a.maps,a.maps_sha256,row['seed'])
        target_data=next(r for r in onset['analyses'] if r['run']==name);source=target_data['bounding_source']
        final_bias=np.array(records[-1]['map_validation']['bias']);target=np.array(source['centre'])-final_bias;half=np.array(source['measured_half'])
        filters={name:TemporalCaution(*args) for name,args in CONFIGS.items()}
        timelines={name:[] for name in ['raw',*CONFIGS]}
        for record,t in zip(records,row['control_trace']):
            raw_frame=row['source_onset_frames'][str(float(record['delivered_stamp']))]
            frame=ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in raw_frame.items()})
            now=record['snapshot']['now'];bias=np.array(record['map_validation']['bias']);position=np.array(record['position'])
            waypoint=t['nav_waypoint']
            if waypoint is None:waypoint=position
            raw=find_cue(frame,now,position,np.array(waypoint),prior.boxes,bias,record['map_validation']['ready'])
            cues={'raw':raw,**{name:f.update(frame,now,prior.boxes,bias,raw) for name,f in filters.items()}}
            for score,cue in cues.items():
                within=False;selected=False
                if cue['count']:
                    ids=np.array(cue['indices']);points=frame.position+frame.offset-bias+frame.rays[ids]*frame.ranges[ids,None]
                    take=np.all(np.abs(points[:,:2]-target[:2])<=half[:2]+.06,axis=1)
                    within=bool(take.any());selected=bool(take[np.flatnonzero(ids==cue['selected_index'])[0]])
                timelines[score].append(dict(control_number=record['control_number'],now=now,frame_stamp=frame.stamp,warning=bool(cue['count']),warning_return_in_terminal_region=within,selected_cue_in_terminal_region=selected,reason=cue['reason']))
        summaries=[]
        deadline=target_data['latest_optimistic_candidate_control']
        for score,rows in timelines.items():
            first=next((r['control_number'] for r in rows if r['warning_return_in_terminal_region']),None)
            selected=next((r['control_number'] for r in rows if r['selected_cue_in_terminal_region']),None)
            summaries.append(dict(score=score,warning_ticks=sum(r['warning'] for r in rows),unique_warning_frames=len({r['frame_stamp'] for r in rows if r['warning']}),first_terminal_region_warning=first,first_selected_terminal_region_warning=selected,selected_warning_no_later_than_sampled_optimistic_deadline=selected is not None and deadline is not None and selected<=deadline))
        analyses.append(dict(run=name,input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),latest_sampled_optimistic_candidate_control=deadline,summaries=summaries,timelines=timelines))
    result=dict(analyses=analyses,scope='Scores consume only the original delivered frames, original registration and original waypoint. Terminal region and sampled recovery deadline are hindsight evaluator labels. Fixed-trajectory replay, not closed-loop policy execution; no caution latch, retreat synthesis or independent guard certificate. Positive timing is not proven recovery.')
    a.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps([{k:r[k] for k in ['run','latest_sampled_optimistic_candidate_control','summaries']} for r in analyses]))

if __name__=='__main__':main()

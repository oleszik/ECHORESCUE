"""Inherited task/physical gates plus measured-background witness accounting."""
import numpy as np
from .room_provisional_robust_evaluation import assess as previous_assess

def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_provisional_robust_v14h';result=previous_assess(adapted);gates=result['gates'];gates['correct_profile']=row['safety_profile']=='room_traffic_background_v15'
    def witness(t):
        records=t.get('background_suppressed',[])
        if type(t.get('background_cells')) is not int or not 0<=t['background_cells']<=12000 or type(t.get('planner_background_suppressed_count')) is not int or t['planner_background_suppressed_count']!=len(records):return False
        for q in records:
            if q.get('kind') not in ['preexisting_surface','retained_surface','approved_surface']:return False
            fields=['stamp','support_fraction','reference_mature_stamp','reference_cutoff']
            if not all(np.isfinite(q.get(k,np.nan)) for k in fields):return False
            if not (.9<=q['support_fraction']<=1. and q['reference_mature_stamp']<=q['reference_cutoff']+1e-8 and q['reference_mature_stamp']<=t['control_frame_stamp']-.05+1e-8):return False
            c=np.asarray(q.get('centre',[]))
            if c.shape!=(3,) or not np.isfinite(c).all() or type(q.get('retained')) is not bool:return False
        return True
    gates['background_witnesses']=all(witness(t) for t in row['control_trace']);result['passed']=bool(all(gates.values()));return result

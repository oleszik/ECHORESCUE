"""Preserved physical gates plus independent face-evidence witness checks."""
import numpy as np
from .room_background_patches_evaluation import assess as previous_assess


def assess(row):
    adapted=dict(row);adapted['safety_profile']='room_traffic_background_patches_v15b'
    result=previous_assess(adapted);gates=result['gates']
    gates['correct_profile']=row['safety_profile']=='room_traffic_faces_v16'
    def valid(t):
        if not (type(t.get('face_history_frames')) is int and 0<=t['face_history_frames']<=16):return False
        for q in t['background_suppressed']:
            if 'face_evidence' not in q:continue
            w=q['face_evidence']
            if w.get('axis') not in [0,1] or type(w.get('scans')) is not int or not 4<=w['scans']<=16:return False
            if not all(np.isfinite(w.get(k,np.nan)) for k in ['first','mature','normal_span','tangent_span']):return False
            if not (w['mature']-w['first']>=.7-1e-8 and w['mature']<=q['reference_cutoff']+1e-8 and abs(w['mature']-q['reference_mature_stamp'])<=1e-8 and 0<=w['normal_span']<=.06 and 0<=w['tangent_span']<=.10):return False
        return True
    gates['stationary_face_witnesses']=all(valid(t) for t in row['control_trace'])
    result['passed']=bool(all(gates.values()));return result

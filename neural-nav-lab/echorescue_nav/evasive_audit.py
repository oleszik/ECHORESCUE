"""Independent V14 emergency modality/cap and normal recovery contracts."""
import json,hashlib
from pathlib import Path
import numpy as np
from .outage_audit import audit_trace

def audit(trace,backup=True):
    errors=[];normal=[];emergency=0
    for i,x in enumerate(trace):
        age=x.get('lidar_age',x.get('control_sensor_age'));cmd=np.asarray(x['safe_command']);mode=x['mode'];n=np.linalg.norm(cmd)
        is_emergency=mode in ['lidar_emergency','acoustic_emergency']
        if is_emergency:
            emergency+=1
            valid=(x['control_frame_valid'] and np.isfinite(age) and 0<=age<=.35 and n<=.500001) if mode=='lidar_emergency' else (x['echo_valid'] and np.isfinite(x['echo_age']) and 0<=x['echo_age']<=.2 and n<=.400001)
            if not valid or not np.isfinite(cmd).all():errors.append(i)
        normal.append(dict(mode=mode,control_sensor_age=age,control_frame_stamp=x['control_frame_stamp'],control_frame_valid=x['control_frame_valid'],safe_command=np.zeros(3).tolist() if is_emergency else cmd.tolist()))
    recovery=audit_trace(normal);return dict(passed=not errors and recovery['passed'],emergency_cycles=emergency,modality_violations=errors,lidar_recovery_audit=recovery)

def verify_frozen():
    d=json.loads(Path('experiments/evasive_v14/frozen.json').read_text())
    for n,h in d['source_sha256'].items():
        if hashlib.sha256(Path(n).read_bytes()).hexdigest()!=h:raise ValueError('Frozen V14 source changed: '+n)
    if hashlib.sha256(Path(d['model']).read_bytes()).hexdigest()!=d['model_sha256']:raise ValueError('Frozen V14 model changed')
    return d

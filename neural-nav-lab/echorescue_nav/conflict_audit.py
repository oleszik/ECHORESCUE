"""Independent V11 measurement-contract auditor, never called by control."""
import json,hashlib
from pathlib import Path
import numpy as np
from .outage_audit import audit_trace

def audit(rows,backup):
    errors=[];lidar=[];blind=0;moving=0
    for i,x in enumerate(rows):
        age=x.get('lidar_age',x.get('control_sensor_age'));cmd=np.asarray(x['safe_command']);stale=age>.35
        if stale:
            blind+=1
            if np.linalg.norm(cmd)>1e-9:
                moving+=1
                if not backup or x['mode']!='acoustic' or not x['echo_valid'] or not 0<=x['echo_age']<=.2 or not np.isfinite(cmd).all() or np.linalg.norm(cmd)>.400001:errors.append(i)
        y=dict(mode=x['mode'],control_sensor_age=age,control_frame_stamp=x['control_frame_stamp'],control_frame_valid=x['control_frame_valid'],safe_command=(np.zeros(3).tolist() if stale and backup else cmd.tolist()));lidar.append(y)
    base=audit_trace(lidar)
    return dict(passed=not errors and base['passed'],modality_violations=errors,lidar_recovery_audit=base,blind_cycles=blind,acoustic_moving_cycles=moving)

def verify_frozen():
    d=json.loads(Path('experiments/conflict_v11/frozen.json').read_text())
    for name,h in d['source_sha256'].items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=h:raise ValueError('Frozen experiment source changed: '+name)
    if hashlib.sha256(Path(d['model']).read_bytes()).hexdigest()!=d['model_sha256']:raise ValueError('Frozen model changed')
    return d

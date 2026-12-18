"""One immutable measured snapshot; no environment stepping or commands here."""
from time import perf_counter
from types import SimpleNamespace
import hashlib,json
import numpy as np
from .robust_sensing import ScanFrame,valid_frame
from .room_continuity_safety import ContinuityShield as MappedShield
from .room_refuge_continuity import witness

def pack(frame,position,velocity,age,acceleration=3.):
    raw=None if frame is None else dict(stamp=float(frame.stamp),position=np.asarray(frame.position).tolist(),rays=np.asarray(frame.rays).tolist(),ranges=np.asarray(frame.ranges).tolist(),offset=np.asarray(frame.offset).tolist())
    return dict(frame=raw,position=np.asarray(position).tolist(),velocity=np.asarray(velocity).tolist(),age=float(age),acceleration=float(acceleration))

def input_sha256(inputs):return hashlib.sha256(json.dumps(inputs,sort_keys=True).encode()).hexdigest()

def evaluate(inputs,static_prior):
    start=perf_counter();record=dict(admitted=False,reason='invalid_inputs',input_sha256=input_sha256(inputs),programmes_checked=0,hold_timed_bound_m=None,hold_extension_bound_m=None,launch_pose_reserve_m=None,terminal_speed_m_s=None)
    try:
        try:
            position=np.array(inputs['position'],float);velocity=np.array(inputs['velocity'],float);age=float(inputs['age']);acceleration=float(inputs['acceleration']);raw=inputs['frame']
            frame=None if raw is None else ScanFrame(**{k:float(v) if k=='stamp' else np.array(v,float) for k,v in raw.items()})
        except (KeyError,TypeError,ValueError,OverflowError):return record
        valid=position.shape==(3,) and velocity.shape==(3,) and np.isfinite(position).all() and np.isfinite(velocity).all() and np.isfinite(age) and 0<=age<=.35 and np.isfinite(acceleration) and acceleration>0 and frame is not None
        if valid:
            valid=frame.position.shape==(3,) and frame.offset.shape==(3,) and frame.rays.ndim==2 and frame.rays.shape[1]==3 and frame.ranges.ndim==1 and len(frame.ranges)==len(frame.rays) and valid_frame(frame)
            if valid:valid=bool(np.all(np.abs(np.linalg.norm(frame.rays,axis=1)-1.)<=1e-5))
        if not valid:
            record['reason']='sensor_or_state_unavailable';return record
        owner=SimpleNamespace(frame=frame,sensor_age=age,estimated_pos=position,prediction_acceleration=acceleration,proposed_control_plan=None)
        guard=MappedShield(owner,static_prior);cap=guard.observe(velocity)
        if cap<=0 or guard.engine is None:
            record['reason']='sensor_not_ready';return record
        zero=np.zeros((1,18,3));result=guard.engine.evaluate(zero,velocity)
        valid,reserve,_,_=guard.admission(result,zero);valid=guard.reserve_mask(valid,zero)
        pose_reserve=float(guard.engine.refuge_bounds(position)[0])
        record.update(programmes_checked=1,hold_timed_bound_m=float(result.minimum[0]),hold_extension_bound_m=float(reserve[0]),launch_pose_reserve_m=pose_reserve,terminal_speed_m_s=float(result.terminal_speed[0]))
        admitted=bool(valid[0] and pose_reserve>=1. and reserve[0]>=1.)
        admitted &= guard.map_observation.ready
        record.update(admitted=admitted,reason=('certified_launch_hold' if admitted else ('map_not_validated' if not guard.map_observation.ready else 'launch_hold_not_admissible')),map_validation=guard.map_observation.summary,map_retired=guard.map_retired,continuity=witness(guard.engine,np.zeros(3),velocity,guard.anchor,guard.cap))
        return record
    finally:record['compute_seconds']=perf_counter()-start

def same_decision(a,b):
    fields=['admitted','reason','input_sha256','programmes_checked','hold_timed_bound_m','hold_extension_bound_m','launch_pose_reserve_m','terminal_speed_m_s']
    for k in fields:
        x,y=a.get(k),b.get(k)
        if x is None or y is None:
            if x is not y:return False
        elif isinstance(x,(float,np.floating)):
            if not np.isfinite([x,y]).all() or abs(x-y)>1e-8:return False
        elif x!=y:return False
    return True

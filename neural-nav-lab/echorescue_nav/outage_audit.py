"""Independent trace-level recovery specification audit; no production gate calls."""
import numpy as np

def audit_trace(trace):
    waiting=False;last=None;fresh=0;ramp=None;violations=[];blind=0;releases=0
    for i,s in enumerate(trace):
        age=s['control_sensor_age'];stamp=s['control_frame_stamp'];now=stamp+age;norm=float(np.linalg.norm(s['safe_command']))
        valid=s['control_frame_valid'] and np.isfinite(age) and 0<=age<=.35
        if not valid:
            blind+=1;waiting=True;fresh=0;last=stamp;ramp=None;cap=0.
        else:
            if waiting:
                if last is None or stamp>last+1e-6:fresh+=1;last=stamp
                if fresh<3:cap=0.
                else:waiting=False;ramp=now;releases+=1;cap=.15
            else:cap=min(.5,.15+.35*max(0,now-ramp)) if ramp is not None else .5
        if not np.isfinite(norm) or norm>cap+1e-8:violations.append(dict(cycle=i,mode=s['mode'],norm=norm,allowed=cap))
    return dict(passed=not violations,cycles=len(trace),blind_cycles=blind,releases=releases,violations=violations)

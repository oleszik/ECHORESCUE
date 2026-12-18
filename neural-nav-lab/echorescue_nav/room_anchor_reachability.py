"""Offline optimistic outer bounds for the unchanged finite admission horizon.

Independent per-axis command bounds relax the command norm constraint. Raw
points, mapped solids, cloud hazards, observed-space and retreat-direction
checks are omitted. An upper bound passing a threshold proves no feasibility.
"""
import itertools
import numpy as np


def propagate(p_lo,p_hi,v_lo,v_hi,u_lo,u_hi,acceleration):
    # v + clip((1.5*u-v)/.35,-a,a)*.1 is monotone in v and u:
    # its v derivative is either 1 or 1-.1/.35, both nonnegative.
    def step(v,u):return v+np.clip((1.5*u-v)/.35,-acceleration,acceleration)*.1
    lo=step(v_lo,u_lo);hi=step(v_hi,u_hi)
    pad=1e-8
    return p_lo+.1*lo-pad,p_hi+.1*hi+pad,lo-pad,hi+pad


def reachable_extension(engine,velocity,cap,anchor=None):
    if not np.isfinite(cap) or cap<0:raise ValueError('Invalid command cap')
    p_lo=engine.base.position.copy();p_hi=p_lo.copy()
    v_lo=np.asarray(velocity,float).copy();v_hi=v_lo.copy()
    if p_lo.shape!=(3,) or v_lo.shape!=(3,) or not np.isfinite(v_lo).all():raise ValueError('Invalid state')
    for i in range(18):
        # Include the exact validation tolerances; actual programmes need a
        # six-step braking suffix, not arbitrary 18-step powered control.
        bound=cap+1e-10 if i<12 else 1e-10
        p_lo,p_hi,v_lo,v_hi=propagate(p_lo,p_hi,v_lo,v_hi,-bound,bound,engine.base.acceleration)
    v_lo=np.maximum(v_lo,-.15);v_hi=np.minimum(v_hi,.15)
    if anchor is not None:
        p_lo=np.maximum(p_lo,np.asarray(anchor)-.30);p_hi=np.minimum(p_hi,np.asarray(anchor)+.30)
    if np.any(p_lo>p_hi) or np.any(v_lo>v_hi):return None
    result=[]
    for i in range(6):
        p_lo,p_hi,v_lo,v_hi=propagate(p_lo,p_hi,v_lo,v_hi,0.,0.,engine.base.acceleration)
        result.append((p_lo.copy(),p_hi.copy()))
    return result


def risk_upper_bound(engine,boxes):
    if boxes is None:return dict(upper_bound_m=None,endpoint_outer_region_empty=True,witness=None)
    best=np.inf;witness=None
    for step,(lo,hi) in enumerate(boxes,19):
        future=step*.1
        # Each coordinate geofence face supplies a valid independent bound.
        face=np.minimum(hi,np.array([10.,10.,4.])-lo)
        value=float(face.min())
        if value<best:best=value;witness=dict(kind='geofence',future_s=future,lo=lo.tolist(),hi=hi.tolist())
        corners=np.array(list(itertools.product(*zip(lo,hi))))
        for model_name,model in [('normal',engine.base),('detection_loss',engine.loss)]:
            for i,q in enumerate(model.tracks):
                duration=model.now-q.stamp+future
                centre=q.centre[:2]+q.velocity[:2]*duration
                uncertainty=(model.unknown_speed if q.uncertain else .12)*duration
                delta=np.abs(corners[:,:2]-centre)-np.maximum(q.half[:2],[.3,.3])-uncertainty
                signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)
                # For one expanded box, clearance is nondecreasing in each
                # absolute coordinate difference. Its maximum over a box is
                # attained at a corner. Do NOT maximize the minimum of all
                # risks by corner samples; that would be unsound.
                value=float(signed.max())
                if value<best:
                    best=value;witness=dict(kind='risk',model=model_name,risk_index=i,source_stamp=float(q.stamp),future_s=future,centre=q.centre.tolist(),half=q.half.tolist(),lo=lo.tolist(),hi=hi.tolist())
    return dict(upper_bound_m=best,endpoint_outer_region_empty=False,witness=witness)


def assess(engine,velocity,cap,anchor):
    new=risk_upper_bound(engine,reachable_extension(engine,velocity,cap))
    ret=None if anchor is None else risk_upper_bound(engine,reachable_extension(engine,velocity,cap,anchor))
    new_impossible=new['endpoint_outer_region_empty'] or new['upper_bound_m']<1.-1e-6
    ret_impossible=anchor is None or ret['endpoint_outer_region_empty'] or ret['upper_bound_m']<.65-1e-6
    return dict(new_refuge=new,return_refuge=ret,active_anchor=anchor is not None,new_refuge_ruled_out=bool(new_impossible),return_refuge_ruled_out=bool(ret_impossible),all_admission_branches_ruled_out=bool(new_impossible and ret_impossible),scope='Optimistic axiswise reachable outer boxes; necessary-condition test only. Measured-state guard model, not physical collision inevitability or a global policy impossibility proof. Positive bounds do not establish feasibility. Outward numerical padding 1e-8 per step; exclusion margin 1e-6.')

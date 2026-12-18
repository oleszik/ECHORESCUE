"""Offline-only sufficient visibility test for a declared solid-sphere model.

No hypothesis is retired. Finite pose/range bounds are assumptions; they are
not established by the simulator's unbounded Gaussian range noise.
"""
import numpy as np


def segment_distance(points,origin,rays,lengths):
    p=np.asarray(points,float).reshape(-1,3);rays=np.asarray(rays,float).reshape(-1,3);lengths=np.asarray(lengths,float)
    if not len(rays):return np.full(len(p),np.inf)
    answer=[]
    for start in range(0,len(p),128):
        delta=p[start:start+128]-origin;projection=delta@rays.T;t=np.clip(projection,0.,lengths[None])
        squared=np.einsum('ij,ij->i',delta,delta)[:,None]-2*t*projection+t*t
        answer.append(np.sqrt(np.maximum(squared.min(1),0.)))
    return np.concatenate(answer) if answer else np.empty(0)


def map_forbidden_margin(points,boxes,radius):
    p=np.asarray(points,float).reshape(-1,3);boxes=np.asarray(boxes,float).reshape(-1,2,3)
    if not len(boxes):return np.full(len(p),-np.inf)
    delta=np.maximum(boxes[None,:,0]-p[:,None],p[:,None]-boxes[None,:,1])
    signed=np.linalg.norm(np.maximum(delta,0.),axis=2)+np.minimum(delta.max(2),0.)
    return radius-signed.min(1)


def coverage_fields(points,frame,now,boxes,radius,*,bias=None,pose_component_bound=.06,range_bound=.10,speed_bound=.8):
    if not np.isfinite([now,radius,pose_component_bound,range_bound,speed_bound]).all() or min(radius,pose_component_bound,range_bound,speed_bound)<0:raise ValueError('Invalid measurement/body bounds')
    age=now-frame.stamp
    if not 0<=age<=.35+1e-8:raise ValueError('Scan unavailable or stale')
    rays=np.asarray(frame.rays,float);ranges=np.asarray(frame.ranges,float)
    if rays.ndim!=2 or rays.shape[1]!=3 or ranges.shape!=(len(rays),) or not np.isfinite(rays).all() or np.any(np.abs(np.linalg.norm(rays,axis=1)-1.)>1e-5):raise ValueError('Invalid measured rays')
    correction=np.zeros(3) if bias is None else np.asarray(bias,float);origin=frame.position+frame.offset-correction
    valid=np.isfinite(ranges)&(ranges>.1)&(ranges<9.9)
    free_length=np.maximum(ranges[valid]-range_bound,0.)
    reserve_radius=radius-np.sqrt(3)*pose_component_bound-speed_bound*age
    free_margin=reserve_radius-segment_distance(points,origin,rays[valid],free_length)
    static_margin=map_forbidden_margin(points,boxes,radius)
    # Optimistically treat missing/max-range rays as free to 10m and extend
    # valid hit segments by the range allowance. A remaining nominal hole is
    # therefore not explained merely by discarding dropout rays.
    optimistic_lengths=np.where(valid,np.minimum(ranges+range_bound,10.),10.)
    nominal_distance=segment_distance(points,origin,rays,optimistic_lengths)
    nominal_hole=np.minimum(nominal_distance-radius,-static_margin)
    return dict(margin=np.maximum(free_margin,static_margin),free_margin=free_margin,static_margin=static_margin,nominal_hole_margin=nominal_hole,effective_free_radius=float(reserve_radius),valid_rays=int(valid.sum()),age=float(age))


def region_grid(centre,half,age,*,speed_bound=.8,pitch=.2,source_padding=.12):
    if not .02<=pitch<=.5 or age<0:raise ValueError('Invalid region sampling')
    c=np.asarray(centre,float);h=np.maximum(np.asarray(half,float)[:2],[.5,.5])+speed_bound*age+source_padding
    lo=np.r_[np.maximum(c[:2]-h,0.),0.];hi=np.r_[np.minimum(c[:2]+h,10.),4.]
    if np.any(hi<lo):raise ValueError('Region outside world')
    axes=[np.linspace(a,b,max(1,int(np.ceil((b-a)/pitch)))+1) for a,b in zip(lo,hi)];spacing=np.array([max(np.diff(a),default=0.) for a in axes]);cover=float(np.linalg.norm(spacing)/2.)
    grid=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1).reshape(-1,3)
    return grid,lo,hi,cover


def assess_region(centre,half,source_stamp,frame,now,boxes,radius,*,bias=None,pitch=.2):
    if source_stamp>frame.stamp+1e-8:raise ValueError('Future source cannot be cleared')
    correction=np.zeros(3) if bias is None else np.asarray(bias,float)
    grid,lo,hi,cover=region_grid(np.asarray(centre)-correction,half,now-source_stamp,pitch=pitch)
    f=coverage_fields(grid,frame,now,boxes,radius,bias=correction)
    cell_cert=f['margin']>cover+1e-8;possible=f['static_margin']<=0.;holes=(f['nominal_hole_margin']>1e-7)&possible
    witness=None
    if holes.any():
        values=np.where(holes,f['nominal_hole_margin'],-np.inf);i=int(np.argmax(values));witness=dict(centre=grid[i].tolist(),sphere_radius_m=radius,nominal_hole_margin_m=float(values[i]))
    return dict(radius_m=radius,source_stamp=float(source_stamp),scan_stamp=float(frame.stamp),now=float(now),bounds=[lo.tolist(),hi.tolist()],grid_points=len(grid),lipschitz_cover_m=cover,effective_free_radius_m=f['effective_free_radius'],valid_rays=f['valid_rays'],map_permitted_sample_points=int(possible.sum()),free_supported_sample_points=int(((f['free_margin']>0)&possible).sum()),whole_region_excluded=bool(cell_cert.all()),certified_grid_neighbourhoods=int(cell_cert.sum()),nominal_hole_sample_points=int(holes.sum()),nominal_hole_witness=witness,scope='Sufficient outer-region sphere exclusion under declared error/size bounds. A grid hole is not proof of a source-consistent reachable actor. Gaussian errors are unbounded; diagnostic only.')

"""Additional planner warnings from delivered foreground returns; no retirement."""
import numpy as np
from .room_static_prior import expected_hits


def find_cue(frame,now,position,waypoint,boxes,bias,ready=True):
    if not ready or frame is None:return dict(reason='map_or_frame_unavailable',count=0)
    age=now-frame.stamp
    if not 0<=age<=.35+1e-8:return dict(reason='stale_or_future_frame',count=0)
    direction=np.asarray(waypoint)-position;length=np.linalg.norm(direction)
    if length<1e-8:return dict(reason='no_route_direction',count=0)
    origin=frame.position+frame.offset
    expected,ids=expected_hits(origin-np.asarray(bias),frame.rays,boxes)
    residual=frame.ranges-expected;points=origin+frame.rays*frame.ranges[:,None]
    delta=points-position;distance=np.linalg.norm(delta,axis=1)
    internal=np.any((boxes[:,0]>0.)&(boxes[:,1]<np.array([10.,10.,4.])),axis=1)
    valid=(ids>=0)&internal[np.maximum(ids,0)]&np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)&(expected>.1)&(expected<9.9)&(residual<-.06)&(points[:,2]>.65)&(points[:,2]<3.35)&(distance<=4.2)&((delta@direction)/np.maximum(distance*length,1e-9)>.25)
    indices=np.flatnonzero(valid)
    if not len(indices):return dict(reason='no_foreground_cue',count=0)
    index=int(indices[np.argmin(residual[indices])])
    return dict(reason='foreground_caution',count=len(indices),indices=indices.tolist(),selected_index=index,centre=points[index].tolist(),stamp=float(frame.stamp),residual_m=float(residual[index]),map_box_id=int(ids[index]))

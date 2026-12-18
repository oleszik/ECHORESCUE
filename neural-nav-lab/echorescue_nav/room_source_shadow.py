"""Offline conditional shape-library forecast; default unknown-shape mode exact.

No flight guard imports this module. The declared library is an additional
operating-envelope assumption, not a general unknown-object classification.
"""
from dataclasses import dataclass
import copy
import numpy as np
from .room_motion_forecast import MotionForecast,readonly
from .room_admission_forecast import AdmissionForecast

@dataclass(frozen=True)
class BodyEnvelope:
    centre:np.ndarray
    half:np.ndarray
    stamp:float
    template:str


def hull_from_fit(fit,stamp,bias,template):
    if fit.get('model_excluded'):return None
    cells=fit.get('surviving_centre_cells')
    if not cells or fit.get('status')=='scan_map_compatibility_unresolved':raise ValueError('Missing complete source cover')
    half=np.array(fit['half_dimensions_m'],float);lo=np.min([c['lo'] for c in cells],axis=0)-half;hi=np.max([c['hi'] for c in cells],axis=0)+half
    if not np.isfinite([lo,hi]).all() or np.any(hi<lo):raise ValueError('Invalid source hull')
    # Current registration uncertainty is additional to source-time bounds.
    return BodyEnvelope(readonly((lo+hi)/2+np.asarray(bias)),readonly((hi-lo)/2+.06),float(stamp),template)


def provisional_indices(forecast,extras):
    """Only the verified provisional suffix may be substituted, never parents."""
    if len(extras)>len(forecast.tracks):raise ValueError('Invalid provisional suffix')
    start=len(forecast.tracks)-len(extras);indices=[]
    for i,q in enumerate(extras,start):
        r=forecast.tracks[i]
        if not (np.array_equal(r.centre,q.centre) and np.array_equal(r.half,q.half) and r.stamp==q.stamp and r.retained==q.retained and r.uncertain==q.uncertain):raise ValueError('Forecast/provisional identity mismatch')
        indices.append(i)
    return indices


class SourceShadowForecast(MotionForecast):
    def __init__(self,generic,bodies,loss_policy,*,loss=False):
        self.generic=generic;self.bodies=tuple(bodies);self.loss_policy=loss_policy;self.loss=loss
        for name in ['position','now','points','tracks','hazards','acceleration','unknown_speed','point_tree','hazard_trees']:setattr(self,name,getattr(generic,name))
        if hasattr(generic,'map_boxes'):self.map_boxes=generic.map_boxes
    def source_bounds(self,positions,future):
        xyz=np.asarray(positions,float).reshape(-1,3);times=np.broadcast_to(future,np.asarray(positions).shape[:-1]).reshape(-1);minimum=np.full(len(xyz),np.inf)
        floor=.5 if self.loss and self.loss_policy=='inherited_floor' else .3
        for b in self.bodies:
            duration=self.now-b.stamp+times
            if np.any(duration<0):raise ValueError('Future source envelope')
            delta=np.abs(xyz[:,:2]-b.centre[:2])-np.maximum(b.half[:2],floor)-self.unknown_speed*duration[:,None]
            signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0.)
            minimum=np.minimum(minimum,signed)
        return minimum.reshape(np.asarray(positions).shape[:-1])
    def motion_clearance(self,positions,future,planar=False):
        return np.minimum(self.generic.motion_clearance(positions,future,planar),self.source_bounds(np.atleast_2d(positions),future))
    def after_detection_loss(self,delay=.1):
        bodies=[BodyEnvelope(b.centre,b.half,b.stamp-delay,b.template) for b in self.bodies]
        return SourceShadowForecast(self.generic.after_detection_loss(delay),bodies,self.loss_policy,loss=True)


class SourceShadowAdmission(AdmissionForecast):
    def bounds(self,positions,future):
        results=super().bounds(positions,future)
        return [np.minimum(bound,model.source_bounds(positions,future)) if isinstance(model,SourceShadowForecast) else bound for bound,model in zip(results,[self.base,self.loss])]


def build_shadow(forecast,replacements,*,declared_library=False,loss_policy='inherited_floor',provisional=None):
    if loss_policy not in ['inherited_floor','preserve_source_geometry']:raise ValueError('Unknown loss policy')
    if not declared_library or not replacements:return forecast
    if any(not isinstance(i,int) or not 0<=i<len(forecast.tracks) or not bodies for i,bodies in replacements.items()):raise ValueError('A source must retain at least one body envelope')
    if provisional is None or not set(replacements).issubset(provisional_indices(forecast,provisional)):raise ValueError('Only a verified provisional suffix may be replaced')
    if any(not forecast.tracks[i].uncertain for i in replacements):raise ValueError('Confirmed motion tracks remain unchanged')
    for bodies in replacements.values():
        for b in bodies:
            if np.asarray(b.centre).shape!=(3,) or np.asarray(b.half).shape!=(3,) or not np.isfinite([b.centre,b.half]).all() or np.any(np.asarray(b.half)<0) or not np.isfinite(b.stamp) or b.stamp>forecast.now:raise ValueError('Invalid or future body envelope')
    generic=copy.copy(forecast);generic.tracks=tuple(q for i,q in enumerate(forecast.tracks) if i not in replacements)
    bodies=[b for group in replacements.values() for b in group]
    return SourceShadowForecast(generic,bodies,loss_policy)

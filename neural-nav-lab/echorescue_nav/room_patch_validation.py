"""Evaluator-only surface attribution, never a deployed mobility classifier."""
import numpy as np

def surface_distance(points,boxes):
    points=np.asarray(points,float).reshape(-1,3);boxes=np.asarray(boxes,float).reshape(-1,2,3)
    if not len(points):return np.empty(0)
    if not len(boxes):return np.full(len(points),np.inf)
    low=boxes[None,:,0];high=boxes[None,:,1];p=points[:,None]
    gap=np.maximum(np.maximum(low-p,p-high),0.);outside=np.linalg.norm(gap,axis=2)
    inside=np.minimum(p-low,high-p).min(2)
    return np.where(outside>0,outside,inside).min(1)

def attribute_patch(points,static_boxes,moving_boxes,tolerance=.15):
    points=np.asarray(points,float).reshape(-1,3)
    if not len(points):return dict(points=0,static_fraction=None,moving_fraction=None,label='unavailable')
    static=float(np.mean(surface_distance(points,static_boxes)<=tolerance));moving=float(np.mean(surface_distance(points,moving_boxes)<=tolerance))
    label='ambiguous' if static>=.9 and moving>=.9 else ('static_supported' if static>=.9 else ('moving_supported' if moving>=.9 else 'unresolved'))
    return dict(points=len(points),static_fraction=static,moving_fraction=moving,label=label)

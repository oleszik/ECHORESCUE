"""Diagnostic-only temporal residual classifier. Never installed as a shield.

Inputs are residuals at owned static-map surface locations, not object labels.
A supported result is a statistical classification, not a motion certificate.
"""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class Decision:
    supported:bool
    mode:str
    reason:str
    independent_future_frames:int=0


def strict_support(residuals):
    r=np.asarray(residuals,float)
    return bool(r.ndim==1 and 4<=len(r)<=512 and np.isfinite(r).all() and np.all((r>=-.06)&(r<=.10)))


def classify(window,stamps,source_stamp,*,retained=False,moving=False,map_ready=True,eligible=True):
    r=np.asarray(window,float);t=np.asarray(stamps,float)
    if r.ndim!=2 or not 1<=len(r)<=24 or not 4<=r.shape[1]<=512 or t.shape!=(len(r),) or not np.isfinite(t).all() or not np.isfinite(source_stamp) or abs(t[0]-source_stamp)>1e-8 or np.any(np.diff(t)<=1e-8):return Decision(False,'reject','invalid_or_duplicate_input')
    if not eligible or not map_ready or moving:return Decision(False,'reject','geometry_map_or_motion_gate')
    if t[-1]-source_stamp>2.:return Decision(False,'reject','expired_source')
    if strict_support(r[0]):return Decision(True,'strict','original_patch_matches')
    if not retained:return Decision(False,'reject','visible_source_not_overridden')
    if len(r)<4 or t[-1]-source_stamp<.3-1e-8:return Decision(False,'reject','insufficient_future_observations')
    if t[-1]-source_stamp>1.:return Decision(False,'reject','temporal_window_expired')
    if not np.isfinite(r).all():return Decision(False,'reject','missing_original_surface_correspondence')
    if np.any((r[0]<-.12)|(r[0]>.10)):return Decision(False,'reject','source_not_noise_compatible')
    future=r[1:];median=np.median(future,axis=0)
    if not strict_support(future[-1]):return Decision(False,'reject','latest_foreground_or_map_mismatch')
    if np.any(future<-.12) or np.any(future>.10) or np.any(median<-.03) or np.any(median>.06):return Decision(False,'reject','persistent_foreground_or_map_mismatch')
    return Decision(True,'delayed','future_original_surface_noise_consistent',len(future))

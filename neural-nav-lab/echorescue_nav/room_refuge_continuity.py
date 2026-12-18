"""Finite lookahead return-to-measured-refuge checks; no world truth inputs."""
import numpy as np

BLIND_MARGIN=.3


def return_certificate(engine,commands,velocity,anchor,cap,margin=BLIND_MARGIN):
    """Check one proposed step followed by feedback return and a brake suffix.

    Future risk times include an additional declared observation-delay reserve.
    This finite certificate does not guarantee recursive feasibility under new
    observations, nor cover objects that are absent from the current forecast.
    """
    commands=np.asarray(commands,float).reshape(-1,3);n=len(commands)
    empty=dict(passed=np.zeros(n,bool),minimum=np.full(n,-np.inf),extension=np.full(n,-np.inf),anchor_error=np.full(n,np.inf),terminal_speed=np.full(n,np.inf))
    if engine is None or anchor is None or not np.isfinite(commands).all():return empty
    anchor=np.asarray(anchor,float)
    if anchor.shape!=(3,) or not np.isfinite(anchor).all():return empty
    p=np.repeat(engine.base.position[None],n,axis=0);v=np.repeat(np.asarray(velocity,float)[None],n,axis=0)
    p,v=engine.advance(p,v,commands);points=[p.copy()];controls=[];terminal_p=None;terminal_v=None
    for step in range(24):
        u=2.*(anchor-p)-.55*v if step<12 else np.zeros_like(v)
        u*=np.minimum(1.,cap/np.maximum(np.linalg.norm(u,axis=1),1e-9))[:,None]
        controls.append(u.copy());p,v=engine.advance(p,v,u);points.append(p.copy())
        if step==17:terminal_p=p.copy();terminal_v=v.copy()
    points=np.stack(points,axis=1);times=np.arange(1,26)[None,:]*.1+margin
    normal,loss=engine.bounds(points,times);bounds=np.minimum(normal,loss)
    minimum=bounds[:,:19].min(1);extension=bounds[:,19:].min(1)
    error=np.linalg.norm(terminal_p-anchor,axis=1);speed=np.linalg.norm(terminal_v,axis=1)
    passed=(minimum>=.65)&(extension>=.65)&(error<=.30)&(speed<=.15)&(np.linalg.norm(commands,axis=1)<=cap+1e-10)
    return dict(passed=passed,minimum=minimum,extension=extension,anchor_error=error,terminal_speed=speed)


def witness(engine,command,velocity,anchor,cap):
    r=return_certificate(engine,np.asarray(command)[None],velocity,anchor,cap)
    return dict(passed=bool(r['passed'][0]),anchor=None if anchor is None else np.asarray(anchor).tolist(),blind_margin_s=BLIND_MARGIN,minimum_m=float(r['minimum'][0]),extension_m=float(r['extension'][0]),anchor_error_m=float(r['anchor_error'][0]),terminal_speed_m_s=float(r['terminal_speed'][0]))


def same_witness(a,b):
    if a.keys()!=b.keys():return False
    for k in a:
        x,y=a[k],b[k]
        if isinstance(x,float):
            if np.isnan(x) or np.isnan(y) or (x!=y and not np.isclose(x,y,rtol=0.,atol=1e-8)):return False
        elif x!=y:return False
    return True

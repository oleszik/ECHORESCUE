"""Bounded measured-view excursions; every programme is untrusted by safety."""
from collections import OrderedDict
import numpy as np
from .room_fast_navigation import FastPauseAgent

def view_metrics(positions,origin,targets,anchor,reserve):
    positions=np.asarray(positions);origin=np.asarray(origin);targets=np.asarray(targets).reshape(-1,3)
    excursion=np.linalg.norm(positions-origin,axis=1);angles=np.zeros(len(positions))
    if len(targets):
        a=targets-origin;b=targets[None]-positions[:,None]
        cosine=np.sum(a[None]*b,axis=2)/np.maximum(np.linalg.norm(a,axis=1)[None]*np.linalg.norm(b,axis=2),1e-9)
        angles=np.arccos(np.clip(cosine,-1.,1.)).max(1)
    k=int(np.argmax(angles))
    return dict(origin=origin.tolist(),peak=positions[k].tolist(),parallax_rad=float(angles[k]),
                max_excursion_m=float(excursion.max()),reserve_m=float(reserve),
                anchor=None if anchor is None else np.asarray(anchor).tolist(),
                return_error_m=None if anchor is None else float(np.linalg.norm(positions[-1]-anchor)))

def view_programmes(engine,position,velocity,cap,anchor,observed):
    # Rank bounded, observed potential endpoints using the SAME reserve model.
    # Endpoint scoring never replaces full trajectory/admission validation.
    offsets=np.stack(np.meshgrid(np.arange(-7,8)*.05,np.arange(-7,8)*.05,[-.15,0.,.15],indexing='ij'),axis=-1).reshape(-1,3)
    points=position+offsets;distance=np.linalg.norm(offsets,axis=1)
    reserve=engine.refuge_bounds(points)
    eligible=observed(points,position)&(distance>=.08)&(distance<=.40)&(reserve>=(1. if anchor is None else .65))
    indices=np.flatnonzero(eligible);score=reserve-.1*distance
    indices=indices[np.argsort(-score[indices],kind='stable')[:10]];targets=points[indices]
    count=len(targets)
    if not count:return np.empty((0,18,3))
    controls=np.zeros((count,18,3));p=np.tile(position,(count,1));v=np.tile(velocity,(count,1))
    for step in range(12):
        target=targets if step<6 or anchor is None else anchor
        u=2.*(target-p)-.55*v
        u*=np.minimum(1.,cap/np.maximum(np.linalg.norm(u,axis=1),1e-9))[:,None]
        controls[:,step]=u;p,v=engine.advance(p,v,u)
    return controls

class ViewpointAgent(FastPauseAgent):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.view_visited=OrderedDict();self.view_remaining=None
        self.view_time=None;self.view_deadline=None;self.view_anchor=None
        self.view_origin=None
        self.view_witness=dict(status='inactive');self.view_programme=None
    def act(self,*args,**kwargs):
        self.view_witness=dict(status='inactive');self.view_programme=None
        return super().act(*args,**kwargs)
    def check(self,plans,velocity,position):
        result=self.advisory.engine.evaluate(plans,velocity)
        valid,reserve,error,kind=self.advisory.admission(result,plans)
        valid=self.advisory.reserve_mask(valid,plans)
        valid &= np.array([self.observed(p,position).all() for p in result.positions])
        return result,valid,reserve,error,kind
    def select_view(self,plan,result,index,reserve,kind,position,targets,now,continuing):
        if not continuing:self.view_origin=np.asarray(position).copy()
        if self.view_anchor is None and kind=='return_to_refuge':self.view_anchor=self.advisory.anchor.copy()
        self.view_programme=plan.copy();self.view_remaining=plan.copy();self.view_time=now
        self.view_witness=dict(status='continuing' if continuing else 'planned',
                              kind=str(kind),deadline=self.view_deadline,started=self.view_deadline-1.8,visited_regions=len(self.view_visited),episode_origin=self.view_origin.tolist(),
                              **view_metrics(result.positions[index],position,targets,self.view_anchor,reserve))
        return plan,0.
    def search(self,position,velocity,goal,waypoint,cap):
        now=self.advisory.forecast.now;targets=np.array([q.centre for q in self.advisory.provisional_hypotheses]).reshape(-1,3)
        checked=0
        if self.view_remaining is not None:
            if now<self.view_deadline-1e-8:
                shift=min(18,max(1,int(round((now-self.view_time)/.1))))
                shifted=np.vstack([self.view_remaining[shift:],np.zeros((shift,3))])
                result,valid,reserve,_,kind=self.check(shifted[None],velocity,position);checked+=1
                returns=self.view_anchor is None or np.linalg.norm(result.positions[0,-1]-self.view_anchor)<=.30
                if valid[0] and returns:
                    self.search_nodes=checked
                    return self.select_view(shifted,result,0,reserve[0],kind[0],position,targets,now,True)
            self.view_remaining=None
        unknown=any(q.visible for q in self.advisory.provisional_hypotheses)
        pause=self.observation_pause.request(now,position,unknown)
        if pause:
            zero=np.zeros((1,18,3));result,valid,_,_,_=self.check(zero,velocity,position);checked+=1
            if valid[0]:
                self.search_nodes=checked;self.observation_pause.status='admissible'
                return zero[0],0.
            self.observation_pause.status='not_admissible'
        requested=.8*(waypoint-position)-.2*velocity
        requested*=min(1.,cap/max(np.linalg.norm(requested),1e-9))
        base,_=self.advisory.candidate_programs(requested,velocity);count=len(base)
        key=tuple(np.floor(np.asarray(position)/[1.,1.,.5]).astype(int))
        eligible=bool(len(targets) and key not in self.view_visited)
        anchor=self.advisory.anchor
        plans=np.concatenate([base,view_programmes(self.advisory.engine,position,velocity,cap,anchor,self.observed)]) if eligible else base
        result,valid,reserve,_,kind=self.check(plans,velocity,position);checked+=len(plans)
        self.search_nodes=checked;assert checked<=88
        choices=[]
        for i in np.flatnonzero(valid[count:])+count:
            w=view_metrics(result.positions[i],position,targets,anchor,reserve[i])
            if w['max_excursion_m']>=.08 and w['parallax_rad']>=.02 and (anchor is None or w['return_error_m']<=.30):
                choices.append((1.5*min(reserve[i],2.)+.5*min(w['parallax_rad'],.35),i))
        if choices:
            i=max(choices)[1];self.view_visited[key]=now
            while len(self.view_visited)>64:self.view_visited.popitem(last=False)
            self.view_anchor=None if anchor is None else anchor.copy();self.view_deadline=now+1.8
            return self.select_view(plans[i],result,i,reserve[i],kind[i],position,targets,now,False)
        self.view_witness=dict(status='no_admissible_view' if eligible else 'inactive')
        # Preserve the original nominal candidate library as the fallback.
        valid[count:]=False
        if not valid.any():return None,-np.inf
        score=-np.linalg.norm(plans[:,0]-requested,axis=1)+.02*np.minimum(result.minimum,2.)
        score[~valid]=-np.inf;i=int(np.argmax(score));plan=plans[i].copy()
        direction=waypoint-position;progress=float(plan[0]@direction/max(np.linalg.norm(direction),1e-9))
        return plan,progress

def forecast_record(f,velocity,cap,anchor,reserve_retreat):
    if f is None:return None
    return dict(position=f.position.tolist(),now=f.now,points=f.points.tolist(),
                tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained) for q in f.tracks],
                hazards=[(t,p.tolist()) for t,p in f.hazards],acceleration=f.acceleration,
                unknown_speed=f.unknown_speed,velocity=np.asarray(velocity).tolist(),cap=cap,
                anchor=None if anchor is None else anchor.tolist(),reserve_retreat=bool(reserve_retreat))

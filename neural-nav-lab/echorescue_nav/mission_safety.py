"""V15 progress-aware emergency authority while normal navigation reacquires."""
import numpy as np
from .escape_safety import EscapeShield
from .robust_sensing import valid_frame
class MissionShield(EscapeShield):
    def __init__(self,env):
        super().__init__(env);self.evasion=None;self.evasion_until=-np.inf;self.emergency_cycles=0;self.emergency_mode='normal'
    def filter(self,command,velocity,ranges=None,rays=None,age=0.):
        e=self.env;v=np.asarray(velocity,float);self.emergency_mode='normal'
        if not np.all(np.isfinite(e.estimated_pos)) or not np.all(np.isfinite(v)):
            self.last_command=np.zeros(3);self.emergency_mode='hold';return self.last_command.copy(),True
        normal,changed=super().filter(command,v,ranges,rays,age)
        if self.backup_mode=='acoustic':self.emergency_mode='acoustic_emergency'
        lidar=valid_frame(e.frame) and np.isfinite(e.sensor_age) and 0<=e.sensor_age<=.35
        echo=getattr(e,'echo_frame',None);ea=getattr(e,'echo_age',np.inf);audio=valid_frame(echo) and np.isfinite(ea) and 0<=ea<=.2
        if lidar:
            f=e.frame;fa=e.sensor_age;cap=.5;source='lidar_emergency';self.return_tracker.update(f)
        elif audio:f=echo;fa=ea;cap=.4;source='acoustic_emergency'
        else:
            self.last_command=np.zeros(3);self.emergency_mode='hold';return self.last_command.copy(),True
        now=f.stamp+fa
        tracks=[q for q in self.return_tracker.tracks if now-q.stamp<=.8 and q.count>=3 and not self.return_tracker.is_static(q) and np.linalg.norm(q.velocity)>.15]
        threats=[]
        for q in tracks:
            centre=q.centre+q.velocity*(now-q.stamp);half=np.maximum(q.half[:2],[.55,.55]);gap=np.linalg.norm(np.maximum(np.abs(e.estimated_pos[:2]-centre[:2])-half,0))
            if gap<1.4:threats.append((gap,q,centre))
        if not lidar and audio:
            close=(np.abs(f.rays[:,2])<.2)&(f.ranges>.05)&(f.ranges<2.8)
            if close.any():
                if self.evasion is None or now>self.evasion_until:
                    k=np.flatnonzero(close)[np.argmin(f.ranges[close])];axis=f.rays[k].copy();axis[2]=0;axis/=max(np.linalg.norm(axis),1e-9);self.evasion=np.array([-axis[1],axis[0],0.])
                self.evasion_until=max(self.evasion_until,now+.6)
        # A measured lateral escape persists through brief freshness interruptions.
        # Fresh acoustic data must still validate every command during LiDAR loss.
        if threats:
            _,q,centre=min(threats,key=lambda z:z[0]);toward=centre-e.estimated_pos;toward[2]=0
            if self.evasion is None or now>self.evasion_until:
                axis=q.velocity.copy();axis[2]=0
                if np.linalg.norm(axis)<.15:axis=toward
                axis/=max(np.linalg.norm(axis),1e-9);side=np.array([-axis[1],axis[0],0.]);self.evasion=side
                # Pick lateral direction using measured free returns/geofence below.
                self.evasion_until=now+1.
            else:self.evasion_until=max(self.evasion_until,now+.5)
        if self.evasion is None or now>self.evasion_until:
            self.evasion=None;return normal,changed
        d=self.evasion;angles=[0.,np.pi,np.pi/4,-np.pi/4,3*np.pi/4,-3*np.pi/4]
        candidates=[]
        for a in angles:
            c,s=np.cos(a),np.sin(a);candidates.append(cap*np.array([c*d[0]-s*d[1],s*d[0]+c*d[1],0.]))
        requested=np.asarray(command,float).copy()
        if not np.all(np.isfinite(requested)):requested=np.zeros(3)
        requested=np.clip(requested,-cap,cap);rn=np.linalg.norm(requested)
        if rn>cap:requested*=cap/rn
        candidates.extend([requested if lidar and self.gate.mode=='normal' else np.zeros(3),np.zeros(3)]);candidates=np.asarray(candidates)
        hit=(f.ranges>.05)&(f.ranges<(9.95 if lidar else 5.95))&np.isfinite(f.ranges);points=f.position+f.offset+f.rays[hit]*f.ranges[hit,None]-e.estimated_pos
        p=np.zeros_like(candidates);vel=np.tile(v,(len(candidates),1));minimum=np.full(len(candidates),np.inf);last=minimum.copy()
        for i in range(12):
            future=(i+1)*.1;vel+=np.clip((candidates*1.5-vel)/.35,-getattr(e,'prediction_acceleration',3.),getattr(e,'prediction_acceleration',3.))*.1;p+=vel*.1;clear=np.full(len(candidates),np.inf)
            for q in tracks:
                centre=q.centre+q.velocity*(now-q.stamp+future);half=np.maximum(q.half[:2],[.55,.55])+.2*future;delta=np.abs(p[:,:2]+e.estimated_pos[:2]-centre[:2])-half
                signed=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(delta.max(1),0);clear=np.minimum(clear,signed)
            if len(points):clear=np.minimum(clear,np.linalg.norm(p[:,None,:]-points[None,:,:],axis=2).min(1)-(0.15 if not lidar else 0.))
            xyz=p+e.estimated_pos;clear=np.minimum(clear,np.minimum(xyz-[.2,.2,.4],[9.8,9.8,3.6]-xyz).min(1));minimum=np.minimum(minimum,clear);last=clear
        feasible=minimum>=.4
        if feasible.any():
            if lidar and self.gate.mode=='normal' and np.linalg.norm(requested)>.05:
                # First preserve the same safety feasibility set, then minimize
                # deviation from the requested mission velocity. Safe waiting
                # can beat unnecessary lateral retreat while traffic passes.
                preference=-np.linalg.norm(candidates-requested,axis=1)+.03*np.minimum(last,2.)
            else:
                preference=np.minimum(last,2.)+.15*(candidates@d)/cap
            preference[~feasible]=-np.inf;index=int(np.argmax(preference))
        else:
            best=minimum.max();ties=minimum>=best-1e-6;index=int(np.argmax(np.where(ties,last,-np.inf)))
        safe=candidates[index].copy()
        if np.linalg.norm(safe)>.05:self.evasion=safe/np.linalg.norm(safe)
        self.last_command=safe;self.emergency_cycles+=1;self.emergency_mode=source;self.backup_mode=source;return safe,True

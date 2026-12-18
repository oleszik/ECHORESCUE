"""Explicit surveyed, immutable-map prior for a separate experiment."""
from dataclasses import dataclass
from pathlib import Path
import hashlib,json
import numpy as np

@dataclass(frozen=True)
class StaticPrior:
    map_id:str
    sha256:str
    boxes:np.ndarray

def load_prior(path,expected_sha256):
    raw=Path(path).read_bytes();actual=hashlib.sha256(raw).hexdigest()
    if actual!=expected_sha256:raise ValueError('Static-map fingerprint mismatch')
    data=json.loads(raw);boxes=np.array(data['static_boxes'],float)
    if data.get('version')!=1 or data.get('frame')!='world' or data.get('immutable_during_mission') is not True or data.get('bounds')!=[10.,10.,4.]:raise ValueError('Unsupported static-map contract')
    if boxes.ndim!=3 or boxes.shape[1:]!=(2,3) or not 1<=len(boxes)<=64 or not np.isfinite(boxes).all() or np.any(boxes[:,1]<=boxes[:,0]):raise ValueError('Invalid static-map geometry')
    boxes.flags.writeable=False
    return StaticPrior(str(data['map_id']),actual,boxes)

def load_manifest(path,expected_sha256,seed):
    raw=Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest()!=expected_sha256:raise ValueError('Map-manifest fingerprint mismatch')
    data=json.loads(raw);entry=data['maps'][str(seed)]
    p=(Path(path).parent/entry['file']).resolve()
    if not p.is_relative_to(Path(path).parent.resolve()):raise ValueError('Map path leaves manifest directory')
    prior=load_prior(p,entry['sha256'])
    if prior.map_id!=entry['map_id']:raise ValueError('Map identity mismatch')
    return prior

def expected_hits(origin,rays,boxes):
    parallel=np.abs(rays)<1e-10;safe=np.where(parallel,1.,rays)
    a=(boxes[None,:,0]-origin)/safe[:,None];b=(boxes[None,:,1]-origin)/safe[:,None]
    lo=np.where(parallel[:,None],-np.inf,np.minimum(a,b));hi=np.where(parallel[:,None],np.inf,np.maximum(a,b))
    invalid=np.any(parallel[:,None]&((origin<boxes[:,0])|(origin>boxes[:,1]))[None],axis=2)
    near,far=lo.max(2),hi.min(2);hit=np.where((far>=np.maximum(near,0))&~invalid,np.maximum(near,0),np.inf)
    index=hit.argmin(1);distance=hit[np.arange(len(rays)),index];index=np.where(distance<9.9,index,-1)
    return np.minimum(distance,10.),index

class MapObservation:
    """Translation-only robust registration; mismatches revoke map retirement."""
    def __init__(self,prior):
        self.prior=prior;self.stamp=-np.inf;self.invalidated=set();self.bias=np.zeros(3)
        self.ready=False;self.matched=np.empty(0,bool);self.box_ids=np.empty(0,int)
        self.summary=dict(ready=False,reason='not_observed')
    def update(self,frame):
        if frame.stamp<=self.stamp:return
        self.stamp=float(frame.stamp);self.ready=False
        hit=np.isfinite(frame.ranges)&(frame.ranges>.1)&(frame.ranges<9.9)
        points=frame.position+frame.offset+frame.rays[hit]*frame.ranges[hit,None]
        bias=np.zeros(3);counts=[]
        for _ in range(2):
            corrected=points-bias;residual=[];counts=[]
            for axis in range(3):
                other=[i for i in range(3) if i!=axis];best=np.full(len(points),np.inf);signed=np.zeros(len(points))
                for lo,hi in self.prior.boxes:
                    interior=np.all((corrected[:,other]>=lo[other]+.05)&(corrected[:,other]<=hi[other]-.05),axis=1)
                    for value in [lo[axis],hi[axis]]:
                        r=corrected[:,axis]-value;take=interior&(np.abs(r)<np.abs(best));best[take]=r[take];signed[take]=r[take]
                valid=np.abs(best)<=.15;counts.append(int(valid.sum()));residual.append(float(np.median(signed[valid])) if valid.any() else 0.)
            bias+=residual
        self.bias=bias
        origin=frame.position+frame.offset-bias;expected,ids=expected_hits(origin,frame.rays,self.prior.boxes)
        matched=hit&(expected>.1)&(expected<9.9)&(np.abs(frame.ranges-expected)<=.06)
        free=hit&(expected>.1)&(expected<9.5)&(frame.ranges>expected+.20)
        for i in np.unique(ids[free]):
            if i>=0 and np.count_nonzero(free&(ids==i))>=2:self.invalidated.add(int(i))
        fraction=float(matched.sum()/max(int(hit.sum()),1))
        inside=bool(np.any(np.all((origin>=self.prior.boxes[:,0])&(origin<=self.prior.boxes[:,1]),axis=1)))
        self.ready=bool(min(counts,default=0)>=12 and np.max(np.abs(bias))<=.15 and fraction>=.65 and not inside and not self.invalidated)
        self.matched=matched;self.box_ids=ids
        self.summary=dict(ready=self.ready,reason='validated' if self.ready else 'map_or_registration_mismatch',stamp=self.stamp,bias=bias.tolist(),axis_support=counts,matched_fraction=fraction,invalidated_boxes=sorted(self.invalidated),map_sha256=self.prior.sha256)

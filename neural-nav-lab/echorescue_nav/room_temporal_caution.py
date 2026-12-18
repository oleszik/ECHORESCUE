"""Source-local warning evidence only; never classifies or retires a risk."""
import numpy as np
from .room_static_prior import expected_hits

class TemporalCaution:
    def __init__(self,min_frames=2,window=.4,score_threshold=0.):
        if min_frames<1 or window<=0 or score_threshold<0:raise ValueError('Invalid warning parameters')
        self.min_frames=int(min_frames);self.window=float(window);self.score_threshold=float(score_threshold)
        self.states=[];self.last_stamp=-np.inf;self.next_id=0
    def update(self,frame,now,boxes,bias,cue):
        age=now-frame.stamp
        if not 0<=age<=.35+1e-8 or cue.get('reason') not in ['foreground_caution','no_foreground_cue']:
            return dict(reason='unavailable_evidence',count=0)
        stamp=float(frame.stamp)
        if stamp<=self.last_stamp+1e-8:return dict(reason='repeated_frame',count=0)
        self.last_stamp=stamp
        self.states=[s for s in self.states if stamp-s['last']<=self.window+1e-8]
        if not cue['count']:return dict(reason='no_current_cue',count=0)
        indices=np.array(cue['indices'],int)
        origin=frame.position+frame.offset-np.asarray(bias)
        rays=frame.rays[indices];ranges=frame.ranges[indices]
        _,ids=expected_hits(origin,rays,boxes)
        points=origin+rays*ranges[:,None]
        touched={}
        for local,index in enumerate(indices):
            point=points[local];box=int(ids[local])
            candidates=[s for s in self.states if s['box']==box and np.linalg.norm(s['centre'][:2]-point[:2])<=.2+.8*max(0.,stamp-s['last'])]
            if candidates:s=min(candidates,key=lambda s:np.linalg.norm(s['centre'][:2]-point[:2]))
            else:
                s=dict(id=self.next_id,box=box,centre=point.copy(),last=stamp,times=[]);self.next_id+=1;self.states.append(s)
            if not s['times'] or abs(s['times'][-1]-stamp)>1e-8:s['times'].append(stamp)
            s['times']=[t for t in s['times'] if stamp-t<=self.window+1e-8]
            s['last']=stamp
            touched.setdefault(s['id'],dict(state=s,indices=[],points=[]))
            touched[s['id']]['indices'].append(int(index));touched[s['id']]['points'].append(point)
        accepted=[];witness=[]
        for item in touched.values():
            s=item['state'];s['centre']=np.mean(item['points'],axis=0)
            times=s['times'];score=float(sum(np.exp(-(stamp-t)/.25) for t in times))
            passes=len(times)>=self.min_frames and score>=self.score_threshold
            witness.append(dict(source_id=s['id'],box_id=s['box'],frames=len(times),span_s=times[-1]-times[0],score=score,confirmed=passes))
            if passes:accepted.extend(item['indices'])
        self.states=self.states[-128:]
        if not accepted:return dict(reason='insufficient_temporal_evidence',count=0,sources=witness)
        accepted=sorted(set(accepted))
        # Prefer the original strongest cue if it passed. Otherwise use the
        # first confirmed current return; no actor truth enters this selection.
        selected=cue['selected_index'] if cue['selected_index'] in accepted else accepted[0]
        point=frame.position+frame.offset+frame.rays[selected]*frame.ranges[selected]
        return dict(reason='temporal_foreground_caution',count=len(accepted),indices=accepted,selected_index=int(selected),centre=point.tolist(),stamp=stamp,sources=witness)

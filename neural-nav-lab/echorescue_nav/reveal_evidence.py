"""Read-only evaluation of track reacquisition after a completed physical gap."""
import numpy as np
class ReacquisitionAudit:
    def __init__(self):self.completed=0;self.pending=None;self.reacquired=0;self.max_delay=0.;self.ever_measured=False;self.absent_since=None;self.max_measured_gap=0.
    def update(self,env,info,t,actor_position):
        if info['completed_reocclusions']>self.completed:
            self.completed=info['completed_reocclusions'];self.pending=t
        confirmed=any(q.count>=3 and not env.shield.tracker.is_static(q) and np.linalg.norm(q.centre[:2]-actor_position[:2])<.95 for q in env.shield.tracker.tracks)
        if confirmed:
            self.ever_measured=True
            if self.absent_since is not None:self.max_measured_gap=max(self.max_measured_gap,t-self.absent_since);self.absent_since=None
        elif self.ever_measured and self.absent_since is None:self.absent_since=t
        if self.pending is not None and confirmed:
            self.reacquired+=1;self.max_delay=max(self.max_delay,t-self.pending);self.pending=None
    def serial(self):return dict(track_reacquisitions=self.reacquired,max_track_reacquisition_delay_s=self.max_delay,max_measured_cluster_gap_s=self.max_measured_gap)

"""Read-only reachability audit during identical v32 policy execution."""
import hashlib
from pathlib import Path
import numpy as np
import echorescue_nav.room_return_region_executive as flight
import echorescue_nav.room_return_region_mission as profile
from echorescue_nav.room_anchor_reachability import assess
from room_return_region_mission import main

OriginalShield=flight.RefugeShield
original_execute=profile.execute
records=[]
previous_anchor=[False]

class CapturedShield(OriginalShield):
    def observe(self,velocity):
        cap=super().observe(velocity)
        active=self.anchor is not None
        record=dict(control_number=len(records)+1,cap=float(cap),anchor=None if not active else self.anchor.tolist(),anchor_loss_transition=bool(previous_anchor[0] and not active),position=self.env.estimated_pos.tolist(),velocity=np.asarray(velocity).tolist())
        previous_anchor[0]=active
        if self.engine is not None and cap>0:
            record['assessment']=assess(self.engine,velocity,cap,self.anchor)
            # This minimal snapshot reconstructs every included risk bound.
            # Omitted geometry cannot reduce optimism or create permission.
            f=self.engine.base
            record['snapshot']=dict(position=f.position.tolist(),now=f.now,acceleration=f.acceleration,unknown_speed=f.unknown_speed,tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained) for q in f.tracks])
            history=np.array(self.refuges).reshape(-1,3)
            record['refuge_history']=[dict(position=p.tolist(),distance_m=float(np.linalg.norm(p-f.position)),reserve_m=float(r)) for p,r in zip(history,self.engine.refuge_bounds(history))] if len(history) else []
        records.append(record)
        return cap
    def select(self,command,velocity):
        answer=super().select(command,velocity)
        if records:records[-1].update(certified=bool(self.certified),selected_plan=self.selected_plan.tolist())
        return answer


def captured_execute(*args,**kwargs):
    records.clear();previous_anchor[0]=False
    row=original_execute(*args,**kwargs)
    row.update(diagnostic_only=True,diagnostic_timing_valid=False,anchor_reachability_records=records.copy(),diagnostic_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),reachability_source_sha256=hashlib.sha256(Path('echorescue_nav/room_anchor_reachability.py').read_bytes()).hexdigest())
    return row

if __name__=='__main__':
    flight.RefugeShield=CapturedShield;profile.execute=captured_execute
    raise SystemExit(main())

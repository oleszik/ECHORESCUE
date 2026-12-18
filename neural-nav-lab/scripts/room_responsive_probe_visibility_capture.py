"""Instrument the frozen probe profile without editing it; timings invalid."""
import hashlib
from pathlib import Path
import numpy as np
import echorescue_nav.room_interval_mapped as flight
import echorescue_nav.room_responsive_probe_mission as profile
from echorescue_nav.room_launch_admission import pack
from room_responsive_probe_mission import main

OriginalShield=flight.RefugeShield
original_execute=profile.execute
records=[]

class CapturedShield(OriginalShield):
    def observe(self,velocity):
        cap=super().observe(velocity)
        if len(records)<256:
            hypotheses=[]
            for q in self.provisional_hypotheses:
                key=(float(q.stamp),tuple(float(v) for v in q.centre));states=[s for s in self.provisional_bank.states if np.linalg.norm(s.centre-q.centre)<1e-8]
                hypotheses.append(dict(centre=q.centre.tolist(),half=q.half.tolist(),stamp=float(q.stamp),retained=bool(q.retained),visible=bool(q.visible),moving_latch=bool(any(s.moving for s in states)),source_proof=self.map_proofs.get(key)))
            records.append(dict(control_number=len(records)+1,inputs=pack(self.env.frame,self.env.estimated_pos,velocity,self.env.sensor_age,getattr(self.env,'prediction_acceleration',3.)),map_validation=self.map_observation.summary.copy(),hypotheses=hypotheses,unknown_speed_bound=float(self.unknown_speed_bound),cap=cap,anchor=None if self.anchor is None else self.anchor.tolist()))
        return cap
    def select(self,command,velocity):
        answer=super().select(command,velocity)
        if records:records[-1].update(selected_plan=self.selected_plan.tolist(),certified=self.certified,terminal_bound=self.admission_terminal_bound)
        return answer


def captured_execute(*args,**kwargs):
    records.clear();row=original_execute(*args,**kwargs)
    row.update(diagnostic_only=True,diagnostic_timing_valid=False,diagnostic_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),visibility_records=records.copy())
    return row

if __name__=='__main__':
    flight.RefugeShield=CapturedShield;profile.execute=captured_execute
    raise SystemExit(main())

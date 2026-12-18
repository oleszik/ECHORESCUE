"""Instrument v21 without editing its frozen inputs. Diagnostic timings excluded."""
import hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.room_launch_admission import pack
import echorescue_nav.room_interval_mapped as executive
from room_interval_mission import main

OriginalShield=executive.RefugeShield
original_execute=executive.execute
records=[]

class CapturedShield(OriginalShield):
    def observe(self,velocity):
        cap=super().observe(velocity)
        if len(records)<256:
            record=dict(inputs=pack(self.env.frame,self.env.estimated_pos,velocity,self.env.sensor_age,getattr(self.env,'prediction_acceleration',3.)),map_validation=self.map_observation.summary.copy(),map_retired=self.map_retired.copy(),cap=cap)
            if self.forecast is not None:
                f=self.forecast
                record['forecast']=dict(position=f.position.tolist(),now=f.now,points=f.points.tolist(),tracks=[dict(centre=q.centre.tolist(),half=q.half.tolist(),velocity=q.velocity.tolist(),stamp=q.stamp,uncertain=q.uncertain,retained=q.retained) for q in f.tracks],hazards=[dict(stamp=t,points=p.tolist()) for t,p in f.hazards],acceleration=f.acceleration,unknown_speed=f.unknown_speed,map_boxes=getattr(f,'map_boxes',np.empty((0,2,3))).tolist())
                record['anchor']=None if self.anchor is None else self.anchor.tolist()
            records.append(record)
        return cap
    def select(self,command,velocity):
        result=super().select(command,velocity)
        if records:
            proposed=getattr(self.env,'proposed_control_plan',None)
            records[-1].update(requested=np.asarray(command).tolist(),proposed=None if proposed is None else np.asarray(proposed).tolist(),selected_plan=self.selected_plan.tolist(),certified=self.certified,admission_kind=self.admission_kind,terminal_bound=self.admission_terminal_bound)
        return result

def captured_execute(*args,**kwargs):
    records.clear();row=original_execute(*args,**kwargs)
    row.update(diagnostic_only=True,diagnostic_timing_valid=False,diagnostic_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),diagnostic_records=records.copy())
    return row

if __name__=='__main__':
    executive.RefugeShield=CapturedShield;executive.execute=captured_execute
    raise SystemExit(main())

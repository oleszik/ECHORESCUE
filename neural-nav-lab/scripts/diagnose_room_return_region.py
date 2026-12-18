"""Counterfactual return plans at frozen v30 failures; never change commands."""
import hashlib
from pathlib import Path
import numpy as np
import echorescue_nav.room_lateral_executive as flight
import echorescue_nav.room_lateral_mission as profile
from echorescue_nav.room_return_region_navigation import return_programs
from room_lateral_mission import main

OriginalShield=flight.RefugeShield
original_execute=profile.execute
records=[]

class CapturedShield(OriginalShield):
    def select(self,command,velocity):
        answer=super().select(command,velocity)
        if not self.certified and self.engine is not None and self.anchor is not None:
            plans=return_programs(self.engine,self.forecast.position,velocity,self.anchor,self.cap)
            result=self.engine.evaluate(plans,velocity);valid,reserve,error,kind=self.admission(result,plans);masked=self.reserve_mask(valid,plans)
            records.append(dict(position=self.forecast.position.tolist(),anchor=self.anchor.tolist(),cap=self.cap,original_terminal_bound_m=self.admission_terminal_bound,original_anchor_error_m=self.admission_anchor_error,checks=[dict(index=i,admission_without_retreat_mask=bool(valid[i]),admitted=bool(masked[i]),reserve_m=float(reserve[i]),anchor_error_m=float(error[i]),normal_minimum_m=float(result.normal_minimum[i]),loss_minimum_m=float(result.loss_minimum[i]),terminal_speed_m_s=float(result.terminal_speed[i]),kind=str(kind[i]),plan=plans[i].tolist()) for i in range(len(plans))]))
        return answer


def captured_execute(*args,**kwargs):
    records.clear();row=original_execute(*args,**kwargs)
    row.update(diagnostic_only=True,diagnostic_timing_valid=False,return_counterfactuals=records.copy(),return_region_generator_sha256=hashlib.sha256(Path('echorescue_nav/room_return_region_navigation.py').read_bytes()).hexdigest(),diagnostic_source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    return row

if __name__=='__main__':
    flight.RefugeShield=CapturedShield;profile.execute=captured_execute
    raise SystemExit(main())

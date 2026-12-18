"""Early retreat priority, revalidated refuge history and preferred-plan fast path."""
from collections import deque
from time import perf_counter
import numpy as np
from .room_admission_safety import AdmissionShield

class ReserveShield(AdmissionShield):
    # At most 2 preferred checks plus 76 checks in a fallback batch.
    max_programmes=88
    def __init__(self,env):
        super().__init__(env);self.reserve_retreat=False
    def observe(self,velocity):
        history=deque((p.copy() for p in self.refuges),maxlen=64)
        cap=super().observe(velocity);self.reserve_retreat=False
        if not cap:
            # Keep geometric history only. No active anchor or blind backup is
            # allowed until every candidate is checked against fresh sensing.
            self.refuges=history;return cap
        if self.refuges:
            points=np.array(self.refuges);distance=np.linalg.norm(points-self.forecast.position,axis=1);reserve=self.engine.refuge_bounds(points)
            valid=(distance<=1.)&(reserve>=.65)
            if valid.any():
                protected=valid&(reserve>=1.)
                score=-distance if protected.any() else reserve-.2*distance
                eligible=protected if protected.any() else valid;score[~eligible]=-np.inf;index=int(np.argmax(score));self.anchor=points[index].copy()
                self.reserve_retreat=bool(distance[index]>.35 or reserve[index]<.9)
        return cap
    def reserve_mask(self,valid,plans):
        if self.reserve_retreat and self.anchor is not None:
            axis=self.anchor-self.forecast.position
            return valid&((plans[:,0]@axis)>=-1e-10)
        return valid
    def select(self,command,velocity):
        start=perf_counter();self.admission_certified=False;self.admission_kind='not_admitted';self.admission_terminal_bound=float('nan');self.admission_anchor_error=float('nan');self.programmes_checked=0
        if self.engine is None or self.cap==0:
            answer=super().select(command,velocity);self.select_seconds=perf_counter()-start;return answer
        command=np.asarray(command,float).copy()
        if command.shape!=(3,) or not np.isfinite(command).all():
            self.backup=None;self.cap=0.;answer=super().select(np.zeros(3),velocity);self.select_seconds=perf_counter()-start;return answer
        command*=min(1.,self.cap/max(np.linalg.norm(command),1e-9))
        plans=[];kinds=[]
        try:submitted=np.asarray(getattr(self.env,'proposed_control_plan',None),float)
        except (TypeError,ValueError):submitted=np.empty((0,3))
        if submitted.shape==(18,3) and np.isfinite(submitted).all() and np.linalg.norm(submitted[0]-command)<=1e-8:plans.append(submitted.copy());kinds.append('submitted')
        if self.backup is not None:plans.append(np.vstack([self.backup[1:],np.zeros((1,3))]));kinds.append('stored_backup')
        # Check the at-most-two preferred programmes first. Safety recomputes
        # them from its own forecast; no planner proof is trusted.
        chosen=None;preferred=len(plans)
        if preferred:
            pp=np.array(plans);rr=self.engine.evaluate(pp,velocity);vv,res,err,kind=self.admission(rr,pp)
            vv=self.reserve_mask(vv,pp)
            self.programmes_checked=preferred
            if vv.any():chosen=int(np.flatnonzero(vv)[0]);plans=pp;result=rr;valid=vv;reserve=res;error=err;admission_kind=kind
        if chosen is None:
            base,names=self.candidate_programs(command,velocity)
            plans=np.concatenate([np.array(plans).reshape(-1,18,3),base]);kinds+=names
            assert len(plans)<=self.max_programmes
            result=self.engine.evaluate(plans,velocity);valid,reserve,error,admission_kind=self.admission(result,plans);valid=self.reserve_mask(valid,plans)
            self.programmes_checked+=len(plans)
            if valid.any():
                if self.reserve_retreat:
                    axis=self.anchor-self.forecast.position;axis/=max(np.linalg.norm(axis),1e-9)
                    score=-error+.05*np.minimum(reserve,3.)+.1*(plans[:,0]@axis)
                else:score=-np.linalg.norm(plans[:,0]-command,axis=1)+.03*np.minimum(result.minimum,2.)
                score[~valid]=-np.inf;chosen=int(np.argmax(score))
            else:
                score=result.minimum+.15*np.minimum(reserve,3.);chosen=int(np.argmax(score));self.unavoidable+=1;self.best_effort_escapes+=1;self.brakes+=1
        index=chosen
        self.selected_plan=plans[index].copy();self.selected_plan.flags.writeable=False;self.plan_positions=result.positions[index].copy();self.plan_kind=kinds[index];self.plan_result=result
        self.certified=bool(valid[index]);self.admission_certified=self.certified;self.admission_kind=str(admission_kind[index]) if self.certified else 'not_admitted';self.admission_terminal_bound=float(reserve[index]);self.admission_anchor_error=float(error[index])
        self.last_command=self.selected_plan[0].copy();self.last_clearance=float(result.minimum[index]);self.normal_clearance=float(result.normal_minimum[index]);self.loss_clearance=float(result.loss_minimum[index]);self.terminal_clearance=float(result.terminal_clearance[index]);self.terminal_speed=float(result.terminal_speed[index]);self.backup=self.selected_plan.copy() if self.certified else None
        zero=self.engine.evaluate(np.zeros((18,3)),velocity);self.hold_clearance=self.forecast.hold_clearance(velocity,zero.minimum[0]);self.motion_hold_clearance=float(self.forecast.motion_clearance(self.forecast.position+np.asarray(velocity)*.35,2.4)[0])
        changed=np.linalg.norm(self.last_command-command)>1e-8;self.emergency_mode='normal' if self.certified and not changed else 'lidar_emergency';self.backup_mode='admission_backup';self.escapes+=int(changed);self.motion_vetoes+=int(changed and bool(self.forecast.tracks or self.forecast.hazards));self.unsafe_holds+=int(np.linalg.norm(self.last_command)<1e-8 and not self.certified)
        self.select_seconds=perf_counter()-start;return self.last_command.copy(),bool(changed)

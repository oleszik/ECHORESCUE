"""Fixed-size early admission checks with independently measured refuge history.
The 1.8s model is unchanged; admission adds a return witness and a 2.4s reserve.
"""
from collections import deque
from time import perf_counter
import numpy as np
from .room_timed_safety import TimedShield
from .room_admission_forecast import AdmissionForecast

class AdmissionShield(TimedShield):
    max_programmes=88
    def __init__(self,env):
        super().__init__(env);self.engine=None;self.refuges=deque(maxlen=64);self.anchor=None
        self.admission_certified=False;self.admission_kind='none';self.admission_terminal_bound=float('nan');self.admission_anchor_error=float('nan');self.programmes_checked=0;self.select_seconds=0.;self.filter_seconds=0.
    def observe(self,velocity):
        cap=super().observe(velocity);self.engine=None;self.anchor=None
        if not cap or self.forecast is None:self.refuges.clear();return cap
        self.engine=AdmissionForecast(self.forecast);p=self.forecast.position
        # Remember only actually occupied positions, never future/planner points.
        if self.engine.refuge_bounds(p)[0]>=1.:
            if not self.refuges or np.linalg.norm(p-self.refuges[-1])>.10:self.refuges.append(p.copy())
        if self.refuges:
            points=np.array(self.refuges);distance=np.linalg.norm(points-p,axis=1);reserve=self.engine.refuge_bounds(points)
            valid=(distance<=1.)&(reserve>=.65)
            if valid.any():
                score=reserve-.2*distance;score[~valid]=-np.inf;self.anchor=points[int(np.argmax(score))].copy()
        return cap
    def directions(self,command,velocity):
        values=[np.asarray(command),np.zeros(3),-np.asarray(velocity)/1.5]
        for z in [-1,0,1]:
            for angle in np.arange(8)*np.pi/4:
                d=np.array([np.cos(angle),np.sin(angle),z],float);values.append(self.cap*d/np.linalg.norm(d))
        values.extend([np.array([0,0,self.cap]),np.array([0,0,-self.cap])])
        for angle in np.arange(8)*np.pi/4:values.append(min(.25,self.cap)*np.array([np.cos(angle),np.sin(angle),0]))
        values=np.array(values);values*=np.minimum(1.,self.cap/np.maximum(np.linalg.norm(values,axis=1),1e-9))[:,None]
        return values
    def candidate_programs(self,command,velocity):
        directions=self.directions(command,velocity);n=len(directions)
        forward=np.zeros((n,18,3));forward[:,:12]=directions[:,None,:]
        returns=np.zeros((n,18,3));returns[:,0]=directions
        p=np.tile(self.forecast.position,(n,1));v=np.tile(velocity,(n,1));p,v=self.engine.advance(p,v,directions)
        if self.anchor is not None:
            for step in range(1,12):
                u=2.*(self.anchor-p)-.55*v;u*=np.minimum(1.,self.cap/np.maximum(np.linalg.norm(u,axis=1),1e-9))[:,None]
                returns[:,step]=u;p,v=self.engine.advance(p,v,u)
        return np.concatenate([forward,returns]),['advance_to_refuge']*n+['return_to_refuge']*n
    def admission(self,result,programmes):
        reserve=self.engine.extension_bounds(result);error=np.full(len(programmes),np.inf)
        if self.anchor is not None:error=np.linalg.norm(result.positions[:,-1]-self.anchor,axis=1)
        # Either retain a reachable measured refuge, or reach a more protected
        # new endpoint. Both require the inherited full timed certificate.
        returns=(error<=.30)&(reserve>=.65)
        new=reserve>=1.
        valid=self.engine.valid(result,programmes,self.cap)&(returns|new)
        return valid,reserve,error,np.where(returns,'return_to_refuge','new_refuge')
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
        base,names=self.candidate_programs(command,velocity);preferred=len(plans);plans=np.concatenate([np.array(plans).reshape(-1,18,3),base]);kinds+=names
        assert len(plans)<=self.max_programmes
        result=self.engine.evaluate(plans,velocity);valid,reserve,error,admission_kind=self.admission(result,plans);self.programmes_checked=len(plans)
        if valid[:preferred].any():index=int(np.flatnonzero(valid[:preferred])[0])
        elif valid.any():
            score=-np.linalg.norm(plans[:,0]-command,axis=1)+.03*np.minimum(result.minimum,2.);score[~valid]=-np.inf;index=int(np.argmax(score))
        else:
            score=result.minimum+.15*np.minimum(reserve,3.);index=int(np.argmax(score));self.unavoidable+=1;self.best_effort_escapes+=1;self.brakes+=1
        self.selected_plan=plans[index].copy();self.selected_plan.flags.writeable=False;self.plan_positions=result.positions[index].copy();self.plan_kind=kinds[index];self.plan_result=result
        self.certified=bool(valid[index]);self.admission_certified=self.certified;self.admission_kind=str(admission_kind[index]) if self.certified else 'not_admitted';self.admission_terminal_bound=float(reserve[index]);self.admission_anchor_error=float(error[index])
        self.last_command=self.selected_plan[0].copy();self.last_clearance=float(result.minimum[index]);self.normal_clearance=float(result.normal_minimum[index]);self.loss_clearance=float(result.loss_minimum[index]);self.terminal_clearance=float(result.terminal_clearance[index]);self.terminal_speed=float(result.terminal_speed[index]);self.backup=self.selected_plan.copy() if self.certified else None
        zero=self.engine.evaluate(np.zeros((18,3)),velocity);self.hold_clearance=self.forecast.hold_clearance(velocity,zero.minimum[0]);self.motion_hold_clearance=float(self.forecast.motion_clearance(self.forecast.position+np.asarray(velocity)*.35,2.4)[0])
        changed=np.linalg.norm(self.last_command-command)>1e-8;self.emergency_mode='normal' if self.certified and not changed else 'lidar_emergency';self.backup_mode='admission_backup';self.escapes+=int(changed);self.motion_vetoes+=int(changed and bool(self.forecast.tracks or self.forecast.hazards));self.unsafe_holds+=int(np.linalg.norm(self.last_command)<1e-8 and not self.certified)
        self.select_seconds=perf_counter()-start;return self.last_command.copy(),bool(changed)
    def filter(self,command,velocity,*args,**kwargs):
        start=perf_counter();answer=super().filter(command,velocity,*args,**kwargs);self.filter_seconds=perf_counter()-start;return answer

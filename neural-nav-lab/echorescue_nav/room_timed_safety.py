"""Independent validation of untrusted velocity programs with braking backups."""
import numpy as np
from .room_associated_safety import AssociatedShield
from .room_timed_forecast import TimedForecast,primitives

class TimedShield(AssociatedShield):
    def __init__(self,env):
        super().__init__(env);self.selected_plan=np.zeros((18,3));self.backup=None;self.plan_kind='none';self.plan_result=None;self.plan_positions=np.empty((0,3));self.normal_clearance=float('nan');self.loss_clearance=float('nan');self.terminal_clearance=float('nan');self.terminal_speed=float('nan')
    def observe(self,velocity):
        cap=super().observe(velocity)
        if cap==0:self.backup=None
        return cap
    def library(self,command,velocity):
        programs=[];kinds=[]
        for hold in [1,12]:
            plan=np.zeros((18,3));plan[:hold]=command;programs.append(plan);kinds.append('requested_brake')
        for direction in primitives(self.cap):
            plan=np.zeros((18,3));plan[0]=command;plan[1:12]=direction;programs.append(plan);kinds.append('escape_backup')
        # Complete 3D alternatives; all stop for at least the last 0.6s.
        for direction in primitives(self.cap):
            for hold in [1,12]:
                plan=np.zeros((18,3));plan[:hold]=direction;programs.append(plan);kinds.append('independent_backup')
        return np.array(programs),kinds
    def select(self,command,velocity):
        command=np.asarray(command,float).copy();self.certified=False;self.plan_result=None;self.normal_clearance=float('nan');self.loss_clearance=float('nan');self.terminal_clearance=float('nan');self.terminal_speed=float('nan')
        if self.forecast is None or self.cap==0 or not np.isfinite(command).all():
            self.last_command=np.zeros(3);self.last_clearance=float('nan');self.selected_plan=np.zeros((18,3));self.backup=None;self.plan_kind='freshness_hold';self.plan_positions=np.empty((0,3));self.brakes+=1
            return self.last_command.copy(),True
        command*=min(1.,self.cap/max(np.linalg.norm(command),1e-9));engine=TimedForecast(self.forecast)
        submitted=getattr(self.env,'proposed_control_plan',None);preferred=[];names=[]
        if submitted is not None:
            try:proposed=np.asarray(submitted,float)
            except (TypeError,ValueError):proposed=np.empty((0,3))
            if proposed.shape==(18,3) and np.isfinite(proposed).all() and np.linalg.norm(proposed[0]-command)<=1e-8:
                preferred.append(proposed.copy());names.append('submitted')
        if self.backup is not None:
            preferred.append(np.vstack([self.backup[1:],np.zeros((1,3))]));names.append('stored_backup')
        chosen=None;programs=None;result=None;kinds=None
        if preferred:
            pp=np.array(preferred);rr=engine.evaluate(pp,velocity);valid=engine.valid(rr,pp,self.cap)
            if valid.any():
                chosen=int(np.flatnonzero(valid)[0]);programs=pp;result=rr;kinds=names
        if chosen is None:
            programs,kinds=self.library(command,velocity);result=engine.evaluate(programs,velocity);valid=engine.valid(result,programs,self.cap)
            if valid.any():
                # Goal blind: keep a valid first request when possible; otherwise
                # minimize intervention, with clearance only a secondary score.
                score=-np.linalg.norm(programs[:,0]-command,axis=1)+.03*np.minimum(result.minimum,2.)
                score[~valid]=-np.inf;chosen=int(np.argmax(score))
            else:
                # No false certificate or silent unsafe-hover claim. Use best
                # modeled improvement while preserving the recorded failure.
                score=result.minimum+.15*np.minimum(result.terminal_clearance,3.);chosen=int(np.argmax(score));self.unavoidable+=1;self.best_effort_escapes+=1;self.brakes+=1
        self.selected_plan=programs[chosen].copy();self.selected_plan.flags.writeable=False
        self.plan_positions=result.positions[chosen].copy();self.plan_kind=kinds[chosen];self.plan_result=result
        self.last_command=self.selected_plan[0].copy();self.last_clearance=float(result.minimum[chosen]);self.normal_clearance=float(result.normal_minimum[chosen]);self.loss_clearance=float(result.loss_minimum[chosen]);self.terminal_clearance=float(result.terminal_clearance[chosen]);self.terminal_speed=float(result.terminal_speed[chosen]);self.certified=bool(engine.valid(result,programs,self.cap)[chosen])
        self.backup=self.selected_plan.copy() if self.certified else None
        short=self.forecast.rollout(np.zeros(3),velocity)[0][0];self.hold_clearance=self.forecast.hold_clearance(velocity,short);self.motion_hold_clearance=float(self.forecast.motion_clearance(self.forecast.position+np.asarray(velocity)*.35,2.4)[0])
        changed=np.linalg.norm(self.last_command-command)>1e-8
        self.emergency_mode='normal' if self.certified and not changed else 'lidar_emergency';self.backup_mode='timed_backup';self.escapes+=int(changed);self.motion_vetoes+=int(changed and bool(self.forecast.tracks or self.forecast.hazards))
        if np.linalg.norm(self.last_command)<1e-8 and not self.certified:self.unsafe_holds+=1
        return self.last_command.copy(),bool(changed)

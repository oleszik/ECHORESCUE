"""Expand the timed guard's fallback search without changing its certificate."""
import numpy as np
from .room_timed_safety import TimedShield
from .room_timed_forecast import TimedForecast,primitives

class TurningShield(TimedShield):
    def __init__(self,env):
        super().__init__(env);self.turning_searches=0;self.turning_programmes_checked=0
    def library(self,command,velocity):
        base,kinds=super().library(command,velocity);engine=TimedForecast(self.forecast)
        if engine.valid(engine.evaluate(base,velocity),base,self.cap).any():return base,kinds
        self.turning_searches+=1;vectors=primitives(self.cap);n=len(vectors)
        best_base=base;best_kinds=kinds;best_bound=-np.inf
        for split in [1,3,6,9,11]:
            plans=np.zeros((n*n,18,3));plans[:,:split]=np.repeat(vectors,n,axis=0)[:,None,:];plans[:,split:12]=np.tile(vectors,(n,1))[:,None,:]
            result=engine.evaluate(plans,velocity);self.turning_programmes_checked+=len(plans)
            valid=engine.valid(result,plans,self.cap)
            if valid.any():
                # The parent selects the least intrusive certified first command.
                return np.concatenate([base,plans[valid]]),kinds+['two_direction_backup']*int(valid.sum())
            index=int(np.argmax(result.minimum+.15*np.minimum(result.terminal_clearance,3.)))
            score=float(result.minimum[index]+.15*min(result.terminal_clearance[index],3.))
            if score>best_bound:best_bound=score;best_base=np.concatenate([base,plans[index:index+1]]);best_kinds=kinds+['two_direction_best_effort']
        return best_base,best_kinds

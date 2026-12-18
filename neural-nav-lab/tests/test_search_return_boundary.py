"""Regression for simulator truth leaking into mission transitions."""
from types import SimpleNamespace
import numpy as np
from echorescue_nav.search_return import execute,MissionPlan

class Plant:
 def __init__(self,collision=False):self.collision=collision;self.resets=0
 def reset(self,seed=None):
  self.resets+=1;self.steps=0;self.dt=.1;self.pos=np.array([5.,5.,2.]);self.estimated_pos=np.array([1.,1.,2.]);self.goal=self.pos.copy();self.velocity=np.zeros(3);self.boxes=np.empty((0,2,3));self.sensor_age=0.;self.echo_age=0.;self.dynamic_scene=True;self.closed=False
  self.shield=SimpleNamespace(emergency_mode='normal',backup_mode='lidar',gate=SimpleNamespace(mode='normal'),last_command=np.zeros(3));self.frame=SimpleNamespace(stamp=0.,position=self.estimated_pos,rays=np.tile([1.,0,0],(8,1)),ranges=np.full(8,10.),offset=np.zeros(3));self.echo_frame=self.frame
  return np.zeros(3),{}
 def _observe(self):return np.zeros(3)
 def step(self,action):
  self.steps+=1;self.frame.stamp=self.steps*.1;self.closed=True
  # The evaluator says arrived, while measured position is far from the goal.
  return np.zeros(3),0.,True,False,dict(success=not self.collision,collision=self.collision,min_dynamic_clearance=1.)

class Agent:
 def __init__(self,model):self.planner=SimpleNamespace(path=[])
 def act(self,*args):return np.zeros(3)

def test_evaluator_arrival_cannot_start_measured_search(monkeypatch):
 monkeypatch.setattr('echorescue_nav.outage_safety.RecoveryAgent',Agent);plant=Plant();r=execute(plant,None,1,False,MissionPlan(outbound_steps=2,return_steps=2,braking_steps=5,settle_steps=1))
 assert r['events'][0]['to_phase']=='return' and r['aborted'] and not r['search_completed'];assert plant.resets==1

def test_collision_is_never_cleared_as_a_leg_event(monkeypatch):
 monkeypatch.setattr('echorescue_nav.outage_safety.RecoveryAgent',Agent);plant=Plant(collision=True);r=execute(plant,None,1,False)
 assert r['collision'] and not r['passed'] and r['phase']=='failed' and plant.closed

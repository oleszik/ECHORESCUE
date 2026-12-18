"""Goal-independent local tracking targets; original plant/collision logic retained.

CPU/native step implementations are preserved copies except that the near-target
follower reads navigation_target. Success is still evaluated at the mission goal.
"""
from types import MethodType
import numpy as np
from .robust_env import RobustEnv
from .dynamic_scenes import moving_collision,box_distance
from .geometry import swept_collision

def cpu_step(self,action):
    old=self.pos.copy();t0=self.steps*self.dt
    if self.dynamic_training:target=self.waypoint.copy();before=np.linalg.norm(target-self.estimated_pos)
    # Point-mass speed matches the native half-speed follower.
    command=np.asarray(action)*.5;delta=getattr(self,'navigation_target',self.goal)-self.estimated_pos
    if np.linalg.norm(delta)<1.:command=np.clip(.8*delta-.2*self.velocity,-.5,.5)
    cap=getattr(self,'navigation_speed_cap',.5);command*=min(1.,cap/max(np.linalg.norm(command),1e-9))
    # Collision evaluator uses static geometry here; dynamic relative sweeps
    # are evaluated separately after the actual vehicle integration.
    self.boxes=self.dynamic_scene.boxes
    obs,reward,term,trunc,info=RobustEnv.step(self,command)
    hit=moving_collision(old,self.pos,self.dynamic_scene.movers,t0,self.steps*self.dt)
    if hit:info['collision']=True;info['success']=False;term=True;trunc=False;self.closed=True
    distances=[box_distance(self.pos,m.box(self.steps*self.dt))-.22 for m in self.dynamic_scene.movers]
    self.min_dynamic_clearance=min(self.min_dynamic_clearance,min(distances));self.encounter_steps+=int(min(distances)<2.)
    if self.dynamic_training:
        reward=3*(before-np.linalg.norm(target-self.estimated_pos))-.01+15*info['success']-15*info['collision'];obs=self._planned(obs)
    info.update(min_dynamic_clearance=float(self.min_dynamic_clearance),encounter_steps=self.encounter_steps,brakes=getattr(self.shield,'brakes',0),avoidances=getattr(self.shield,'escapes',0),unavoidable=getattr(self.shield,'unavoidable',0))
    displacement=max(np.linalg.norm(m.position(self.steps*self.dt)-m.position(0.)) for m in self.dynamic_scene.movers)
    self.traffic_displacement=max(getattr(self,'traffic_displacement',0.),displacement)
    info['max_mover_displacement']=self.traffic_displacement
    return obs,float(reward),term,trunc,info

def native_step(self,action):
    if self.closed:raise RuntimeError('reset required')
    old=self.pos.copy();old_movers=[p.copy() for p in self.mover_positions];before=np.linalg.norm(self.goal-old)
    command=np.asarray(action,dtype=float)*.5;delta=getattr(self,'navigation_target',self.goal)-self.estimated_pos
    if np.linalg.norm(delta)<1.:command=np.clip(.8*delta-.2*self.velocity,-.5,.5)
    cap=getattr(self,'navigation_speed_cap',.5);command*=min(1.,cap/max(np.linalg.norm(command),1e-9))
    command,intervened=self.shield.filter(command,self.velocity)
    body=self.rotation.T@(np.clip(command,-1,1)*1.5)
    msg=self.Twist();msg.linear.x,msg.linear.y,msg.linear.z=map(float,body);self.publisher.publish(msg)
    self._advance();self._sync();self.path.append(self.pos.copy());self.steps+=1;self.interventions+=int(intervened)
    collision=bool(self.contacts or swept_collision(old,self.pos,self.boxes,.22))
    distances=[]
    for i,m in enumerate(self.movers):
        collision=collision or swept_collision(old-old_movers[i],self.pos-self.mover_positions[i],np.array([[-m.half,m.half]]),.22)
        distances.append(box_distance(self.pos,np.array([self.mover_positions[i]-m.half,self.mover_positions[i]+m.half]))-.22)
    self.min_dynamic_clearance=min(self.min_dynamic_clearance,min(distances));self.encounter_steps+=int(min(distances)<2.)
    distance=np.linalg.norm(self.goal-self.pos);success=bool(distance<.45 and not collision);term=bool(success or collision);trunc=self.steps>=self.max_steps and not term;self.closed=term or trunc
    if self.closed:self.publisher.publish(self.Twist())
    obs=self._observation();info=self._info(success,bool(collision))
    info.update(sensor_age=self.sensor_age,pose_error=float(np.linalg.norm(self.pos-self.estimated_pos)),yaw=float(np.arctan2(self.rotation[1,0],self.rotation[0,0])),pose_alignment_gap=self.alignment_gap,min_dynamic_clearance=float(self.min_dynamic_clearance),encounter_steps=self.encounter_steps,brakes=self.shield.brakes,avoidances=self.shield.escapes,unavoidable=self.shield.unavoidable,max_motion_error=self.max_motion_error,max_mover_displacement=self.max_mover_displacement,mover_displacements=self.mover_displacements.copy())
    return obs,float(4*(before-distance)-.015+15*success-15*collision),term,trunc,info

def install(env,backend):
    if backend not in ['cpu','native']:raise ValueError(backend)
    env.step=MethodType(cpu_step if backend=='cpu' else native_step,env)

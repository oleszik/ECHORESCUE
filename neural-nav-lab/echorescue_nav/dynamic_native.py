"""Native moving solid bodies driven by Gazebo VelocityControl, not pose teleports."""
import json,time
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .robust_native import RobustNativeEnv
from .dynamic_scenes import make_scene,Mover,box_distance
from .dynamic_sensing import DynamicShield
from .geometry import swept_collision
from .gazebo import generate,add,solid,inertial,plugin

class DynamicNativeEnv(RobustNativeEnv):
    def __init__(self,metadata,stage=3):
        self.mover_odom={};self.dynamic_active=False
        super().__init__(metadata,stage);self.shield=DynamicShield(self)
        self.movers=[Mover.from_dict(d) for d in self.scene['movers']];self.mover_positions=[m.position(0) for m in self.movers]
        from gz.msgs.odometry_pb2 import Odometry
        from gz.msgs.contacts_pb2 import Contacts
        self.node.subscribe(Contacts,'/neural/contacts',self._contacts)
        self.mover_publishers=[]
        for i in range(len(self.movers)):
            self.mover_publishers.append(self.node.advertise(f'/dynamic/mover_{i}/cmd_vel',self.Twist))
            def callback(msg,index=i):
                with self.lock:self.mover_odom[index]=msg
            self.node.subscribe(Odometry,f'/dynamic/mover_{i}/odometry',callback)
    def _sync(self):
        super()._sync()
        if hasattr(self,'movers'):
            with self.lock:
                for i,msg in self.mover_odom.items():
                    p=msg.pose.position;self.mover_positions[i]=np.array([p.x,p.y,p.z])
    def reset(self,*,seed=None,options=None):
        self.dynamic_active=False;self.shield=DynamicShield(self)
        obs,info=super().reset(seed=seed,options=options)
        deadline=time.monotonic()+5
        while len(self.mover_odom)!=len(self.movers) and time.monotonic()<deadline:time.sleep(.01)
        if len(self.mover_odom)!=len(self.movers):raise RuntimeError('Native moving-body odometry unavailable')
        self._sync();self.motion_epoch=self.stamp;self.dynamic_time=0.;self.dynamic_active=True
        self.max_motion_error=0.;self.mover_start=[p.copy() for p in self.mover_positions];self.max_mover_displacement=0.;self.mover_displacements=[0.]*len(self.movers)
        self.min_dynamic_clearance=np.inf;self.encounter_steps=0
        return obs,info
    def _advance(self,iterations=50):
        if not self.dynamic_active:return super()._advance(iterations)
        remaining=iterations
        while remaining:
            n=min(50,remaining);dt=n*.002
            self._sync();t=self.stamp-self.motion_epoch
            for i,(m,pub) in enumerate(zip(self.movers,self.mover_publishers)):
                # Environment-side path driver, isolated from drone control.
                velocity=(m.position(t+dt)-self.mover_positions[i])/dt
                speed=np.linalg.norm(velocity)
                if speed>.8:velocity*=.8/speed
                msg=self.Twist();msg.linear.x,msg.linear.y,msg.linear.z=map(float,velocity);pub.publish(msg)
            super()._advance(n);self._sync();self.dynamic_time=self.stamp-self.motion_epoch
            for i,m in enumerate(self.movers):
                self.max_motion_error=max(self.max_motion_error,float(np.linalg.norm(self.mover_positions[i]-m.position(self.dynamic_time))))
                self.mover_displacements[i]=max(self.mover_displacements[i],float(np.linalg.norm(self.mover_positions[i]-self.mover_start[i])))
                self.max_mover_displacement=max(self.max_mover_displacement,self.mover_displacements[i])
            remaining-=n
    def step(self,action):
        if self.closed:raise RuntimeError('reset required')
        old=self.pos.copy();old_movers=[p.copy() for p in self.mover_positions];before=np.linalg.norm(self.goal-old)
        command=np.asarray(action,dtype=float)*.5;delta=self.goal-self.estimated_pos
        if np.linalg.norm(delta)<1.:command=np.clip(.8*delta-.2*self.velocity,-.5,.5)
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
    def close(self):
        if hasattr(self,'mover_publishers'):
            for p in self.mover_publishers:p.publish(self.Twist())
        super().close()

def generate_dynamic_world(destination,family,seed):
    scene=make_scene(family,seed);generate(destination,seed,0);tree=ET.parse(destination);world=tree.getroot().find('world')
    world.find("model[@name='drone']/pose").text=' '.join(map(str,scene.start))+f' 0 0 {scene.yaw}'
    for i,(lo,hi) in enumerate(scene.boxes[6:],6):
        model=ET.SubElement(world,'model',name=f'obstacle_{i}');add(model,'static','true');add(model,'pose',' '.join(map(str,(lo+hi)/2))+' 0 0 0');solid(ET.SubElement(model,'link',name='body'),'box',' '.join(map(str,hi-lo)))
    for i,m in enumerate(scene.movers):
        model=ET.SubElement(world,'model',name=f'mover_{i}');add(model,'pose',' '.join(map(str,m.position(0)))+' 0 0 0')
        link=ET.SubElement(model,'link',name='body');add(link,'gravity','false');inertial(link,1000,300);solid(link,'box',' '.join(map(str,m.half*2)))
        link.find('visual/material/diffuse').text='.65 .12 .8 1'
        plugin(model,'velocity-control','VelocityControl',topic=f'/dynamic/mover_{i}/cmd_vel')
        plugin(model,'odometry-publisher','OdometryPublisher',dimensions=3,odom_publish_frequency=50,odom_topic=f'/dynamic/mover_{i}/odometry',odom_frame='world',robot_base_frame=f'mover_{i}')
    goal=ET.SubElement(world,'model',name='GREEN_GOAL');add(goal,'static','true');add(goal,'pose',' '.join(map(str,scene.goal))+' 0 0 0')
    visual=ET.SubElement(ET.SubElement(goal,'link',name='goal'),'visual',name='goal_marker');add(visual,'visibility_flags',2);add(visual,'transparency',.5);add(ET.SubElement(ET.SubElement(visual,'geometry'),'sphere'),'radius',.35);add(ET.SubElement(visual,'material'),'diffuse','0 1 .1 1')
    ET.indent(tree);tree.write(destination,encoding='unicode');data=scene.serial();Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2));return data

"""V5 Gazebo adapter: body commands/odometry, noisy pose and delayed native scans."""
from collections import deque
from pathlib import Path
import json
import numpy as np
from .gazebo_env import GazeboNavigationEnv
from .geometry import swept_collision
from .robust_sensing import SensorPipeline,quaternion_rotation,observation,RobustShield

class RobustNativeEnv(GazeboNavigationEnv):
    def __init__(self,metadata,stage=3):
        self.pose_history=deque(maxlen=300);self.fault_stage=stage
        super().__init__(metadata,sensors='lidar');self.max_steps=1200
        self.prediction_acceleration=2.;self.shield=RobustShield(self)
    def _odom(self,msg):
        t=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9;p=msg.pose.position;q=msg.pose.orientation
        with self.lock:
            self.odom=msg;self.pose_history.append((t,np.array([p.x,p.y,p.z]),np.array([q.x,q.y,q.z,q.w])))
    def _request(self,service,request,response_type):
        if service.endswith('/set_pose'):
            yaw=self.scene.get('yaw',0.);request.orientation.z=np.sin(yaw/2);request.orientation.w=np.cos(yaw/2)
        return super()._request(service,request,response_type)
    def _sync(self):
        with self.lock:
            p=self.odom.pose.position;q=self.odom.pose.orientation;v=self.odom.twist.linear
            self.rotation=quaternion_rotation([q.x,q.y,q.z,q.w]);self.pos=np.array([p.x,p.y,p.z])
            self.velocity=self.rotation@np.array([v.x,v.y,v.z])
            self.stamp=self.odom.header.stamp.sec+self.odom.header.stamp.nsec*1e-9
    def reset(self,*,seed=None,options=None):
        self.pipeline=SensorPipeline(int(seed or 0),self.fault_stage)
        return super().reset(seed=seed,options=options)
    def _observation(self):
        self.estimated_pos=self.pipeline.estimate(self.pos,self.stamp)
        with self.lock:
            scan=self.scan
            if scan is None or self.gazebo_imu is None:raise RuntimeError('Native sensors unavailable; no analytic fallback')
            t=scan.header.stamp.sec+scan.header.stamp.nsec*1e-9
            az=scan.angle_min+np.arange(scan.count)*scan.angle_step;el=scan.vertical_angle_min+np.arange(scan.vertical_count)*scan.vertical_angle_step
            az,el=np.meshgrid(az,el);rays=np.c_[np.cos(el.ravel())*np.cos(az.ravel()),np.cos(el.ravel())*np.sin(az.ravel()),np.sin(el.ravel())]
            ranges=np.nan_to_num(np.array(scan.ranges),nan=0,posinf=10,neginf=0)
            history=list(self.pose_history);a=self.gazebo_imu.linear_acceleration;imu=np.array([a.x,a.y,a.z])
        # Interpolate the odometry pose at the native scan timestamp, never the
        # current vehicle pose. The localizer offset is applied to that pose too.
        before=history[0];after=history[-1]
        for sample in history:
            if sample[0]<=t:before=sample
            if sample[0]>=t:after=sample;break
        u=np.clip((t-before[0])/max(1e-9,after[0]-before[0]),0,1)
        p=(1-u)*before[1]+u*after[1];q1,q2=before[2],after[2]
        if np.dot(q1,q2)<0:q2=-q2
        q=(1-u)*q1+u*q2;q/=np.linalg.norm(q);R=quaternion_rotation(q)
        # Native odometry can finish one 20 ms sample behind the scan. Use
        # measured world velocity for bounded end-point extrapolation; reject
        # scans with a larger unbracketed interval instead of inventing a pose.
        gap=t-float(np.clip(t,history[0][0],history[-1][0]));self.alignment_gap=abs(gap)
        if self.alignment_gap<=.025:
            p=p+self.velocity*gap
            measured=p+self.pipeline.offset_at(t)
            self.frame=self.pipeline.scan(t,measured,rays,ranges,R,R@np.array([0,0,.13]))
        elif self.pipeline.current is not None:self.frame=self.pipeline.current
        else:raise RuntimeError('No odometry pose near initial native scan timestamp')
        self.sensor_age=max(0.,self.stamp-self.frame.stamp)
        self.dense_rays=self.frame.rays;self.dense_ranges=self.frame.ranges
        # Specific force is measured in body frame; rotate and remove gravity.
        world_accel=self.rotation@imu-np.array([0,0,9.81])
        return observation(self.estimated_pos,self.goal,self.velocity,world_accel,self.frame)
    def step(self,action):
        if self.closed:raise RuntimeError('reset required')
        old=self.pos.copy();before=np.linalg.norm(self.goal-old)
        command=np.asarray(action,dtype=float)*.5
        delta=self.goal-self.estimated_pos
        if np.linalg.norm(delta)<1.:command=np.clip(.8*delta-.2*self.velocity,-.5,.5)
        command,intervened=self.shield.filter(command,self.velocity)
        body=self.rotation.T@(np.clip(command,-1,1)*1.5)
        msg=self.Twist();msg.linear.x,msg.linear.y,msg.linear.z=map(float,body)
        self.publisher.publish(msg);self._advance();self._sync();self.path.append(self.pos.copy())
        self.steps+=1;self.interventions+=int(intervened)
        collision=bool(self.contacts or swept_collision(old,self.pos,self.boxes,.22));distance=np.linalg.norm(self.goal-self.pos)
        success=bool(distance<.45 and not collision);term=bool(success or collision);trunc=self.steps>=self.max_steps and not term;self.closed=term or trunc
        if self.closed:self.publisher.publish(self.Twist())
        obs=self._observation();info=self._info(success,collision)
        info.update(pose_alignment_gap=self.alignment_gap,sensor_age=self.sensor_age,pose_error=float(np.linalg.norm(self.pos-self.estimated_pos)),yaw=float(np.arctan2(self.rotation[1,0],self.rotation[0,0])))
        return obs,float(4*(before-distance)-.015+15*success-15*collision),term,trunc,info

def generate_robust_world(destination,family,seed,stage=3):
    from .generalization_gazebo import generate_generalization
    import xml.etree.ElementTree as ET
    data=generate_generalization(destination,family,seed)
    yaw=float(np.random.default_rng(seed+709).uniform(-np.pi,np.pi)) if stage>=1 else 0.
    tree=ET.parse(destination);tree.getroot().find("world/model[@name='drone']/pose").text=' '.join(map(str,data['start']))+f' 0 0 {yaw}'
    ET.indent(tree);tree.write(destination,encoding='unicode');data['yaw']=yaw
    Path(destination).with_suffix('.json').write_text(json.dumps(data,indent=2));return data

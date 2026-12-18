"""Evaluation-only stationary-sensor ablation; never changes cohort/control."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.room_clutter_world import layout
from echorescue_nav.room_exploration import Coverage
from echorescue_nav.room_recovery import Coverage as RevisedCoverage
from echorescue_nav.geometry import directions,raycast
from echorescue_nav.robust_sensing import SensorPipeline,yaw_rotation
from echorescue_nav.training import atomic_json
seed=29010000006;data=layout(seed);rooms=data['task']['rooms'];position=np.array([1.6,5.,data['start'][2]]);rotation=yaw_rotation(data['yaw']);body=np.vstack((directions(64,13),[[0,0,1],[0,0,-1]]));rays=body@rotation.T;truth=raycast(position,rays,np.array(data['boxes']))
trackers={name:Coverage(rooms) for name in ['ideal','normal_pipeline','dropout_replaced_with_truth']};trackers['revised']=RevisedCoverage(rooms);pipeline=SensorPipeline(seed,3);samples=[]
for step in range(301):
 now=step*.1;estimate=pipeline.estimate(position,now);frame=pipeline.scan(now,estimate,body,truth,rotation,np.zeros(3));age=now-frame.stamp
 trackers['ideal'].update(frame.stamp,position,rays,truth,age)
 trackers['normal_pipeline'].update(frame.stamp,frame.position,frame.rays,frame.ranges,age)
 trackers['revised'].update(frame.stamp,frame.position,frame.rays,frame.ranges,age)
 corrected=frame.ranges.copy();miss=(corrected>=9.95)&(truth<9.5);corrected[miss]=truth[miss]
 trackers['dropout_replaced_with_truth'].update(frame.stamp,frame.position,frame.rays,corrected,age)
 if step in [10,20,50,100,200,300]:samples.append(dict(step=step,simulation_seconds=now,coverage={k:v.fractions() for k,v in trackers.items()}))
result=dict(scope='Diagnostic only: stationary true pose in room 1; no policy or mission execution',seed=seed,position=position.tolist(),actual_rooms_entered=[0],samples=samples,interpretation='The truth replacement is an evaluator-only causal ablation, not a deployable sensing fix. No cohort source or control command changes.')
Path('experiments/room_recovery_development').mkdir(parents=True,exist_ok=True)
atomic_json(Path('experiments/room_recovery_development')/'coverage-diagnostic.json',result);print(json.dumps(result['samples'][-1],indent=2))

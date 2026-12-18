"""Development trace only: truth is logged after control, never given to agents."""
import json,argparse,torch,numpy as np
from stable_baselines3 import PPO
from echorescue_nav.dynamic_gap_env import GapDynamicEnv
from echorescue_nav.dynamic_gap_tracking import GapAwareAgent
from echorescue_nav.training import atomic_json
p=argparse.ArgumentParser();p.add_argument('--seed',type=int,required=True);p.add_argument('--out',required=True);a=p.parse_args();torch.set_num_threads(1)
e=GapDynamicEnv('doorway');o,_=e.reset(seed=a.seed);agent=GapAwareAgent(PPO.load('runs/dynamic_v6/seed2/checkpoint_000000294912.zip',device='cpu'));rows=[]
for i in range(e.max_steps):
 c=agent.act(o,e.estimated_pos,e.goal,e.frame,e.sensor_age);target=agent.target.copy();o,_,t,tr,info=e.step(c)
 rows.append(dict(time=e.steps*.1,position=e.pos.tolist(),target=target.tolist(),safe=e.shield.last_command.tolist(),clearance=float(e.shield.last_clearance),mover=e.scene.movers[0].position(e.steps*.1).tolist(),route_length=len(agent.planner.path)))
 if t or tr:break
atomic_json(a.out,dict(info=info,rows=rows,boxes=e.scene.boxes.tolist(),start=e.scene.start.tolist(),goal=e.goal.tolist()));print(info)

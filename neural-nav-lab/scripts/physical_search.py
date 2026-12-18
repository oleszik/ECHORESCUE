"""Fresh-scene physical transfer test; never substitutes CPU sensor data."""
import json,subprocess,time,os,argparse
from pathlib import Path
import numpy as np
import torch
from echorescue_nav.gazebo import generate
from echorescue_nav.physical_search import PhysicalPredictiveEnv
from echorescue_nav.training import atomic_json
from echorescue_nav.selected import load_selected


def main():
    torch.set_num_threads(2)
    parser=argparse.ArgumentParser();parser.add_argument('--root',default=None);parser.add_argument('--seed',type=int,default=31000);parser.add_argument('--count',type=int,default=2);args=parser.parse_args()
    root=Path(args.root or f'runs/model-search/physical_run_{time.time_ns()}');root.mkdir(exist_ok=True)
    if (root/'results.json').exists():
        raise ValueError('Output already contains physical results; use a fresh --root')
    model,meta=load_selected()
    results=[]
    for level in range(3):
        for seed in range(args.seed,args.seed+args.count):
            world=root/f'level{level}_seed{seed}.sdf'
            generate(world,seed,level)
            with world.with_suffix('.log').open('w') as log:
                server=subprocess.Popen(['scripts/gazebo.sh','-s','--headless-rendering','-v','2',str(world)],stdout=log,stderr=subprocess.STDOUT)
            env=None
            try:
                time.sleep(2)
                env=PhysicalPredictiveEnv(world.with_suffix('.json'))
                obs,_=env.reset(seed=seed)
                trace=[];start=time.monotonic()
                for _ in range(env.max_steps):
                    action,_=model.predict(obs,deterministic=True)
                    obs,reward,term,trunc,info=env.step(action)
                    trace.append(dict(position=env.pos.tolist(),**info))
                    if term or trunc:break
                row=dict(level=level,seed=seed,seconds=time.monotonic()-start,trace=trace,**info)
                results.append(row)
                print(json.dumps({k:v for k,v in row.items() if k!='trace'}),flush=True)
            finally:
                if env is not None:env.close()
                server.terminate()
                try:server.wait(timeout=10)
                except subprocess.TimeoutExpired:server.kill();server.wait()
            atomic_json(root/'results.json',results)
    print('Physical transfer finished',flush=True)


if __name__=='__main__':main()

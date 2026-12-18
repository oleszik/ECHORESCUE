"""Qualified lab default; initial experiments cannot become the default."""
import argparse,json,hashlib
from pathlib import Path
from .robust_artifacts import verify_candidate
from .training import atomic_json

def selected_card(root=None,model_dir=None):
    root=Path(root) if root else Path(__file__).resolve().parents[1]
    selector=root/'models/qualified_default.json'
    name=model_dir or (json.loads(selector.read_text())['model_dir'] if selector.exists() else 'models/planner_ppo_v10')
    path=(root/name).resolve()
    if not path.is_relative_to((root/'models').resolve()):raise ValueError('Selected model leaves lab model directory')
    card=json.loads((path/'candidate.json').read_text())
    status=card['status']
    if status=='passed_cpu_and_native_outage_gates' and path.name=='planner_ppo_v10':runtime='outage'
    elif status=='passed_simulation_release_gates' and card.get('runtime')=='mission_v15':runtime='mission'
    elif status=='passed_cpu_and_native_expanded_evasive_gates' and card.get('runtime')=='evasive_v14':runtime='evasive'
    else:raise ValueError('Selected model lacks full qualified-default gates')
    verify_candidate(path/'model.zip')
    for n,h in card.get('evidence_sha256',{}).items():
        if hashlib.sha256((path/n).read_bytes()).hexdigest()!=h:raise ValueError('Qualified evidence changed: '+n)
    return path,dict(card,runtime_kind=runtime)

def main():
    p=argparse.ArgumentParser();p.add_argument('--family');p.add_argument('--profile',choices=['static','v6','v7','v8','v9','near']);p.add_argument('--seed',type=int,default=23040000000);p.add_argument('--out',default='results/qualified_rollout.json');a=p.parse_args();path,card=selected_card()
    import torch
    from stable_baselines3 import PPO
    from .outage_safety import RecoveryAgent
    if card['runtime_kind']=='mission':
        from .mission_env import make_env,PROFILES
        profile=a.profile or 'near';env=make_env(profile,a.family or ('crossing_loss' if profile=='near' else list(PROFILES[profile][1])[0]))
    elif card['runtime_kind']=='evasive':
        from .evasive_env import EvasiveEnv
        env=EvasiveEnv(a.family or 'crossing_loss',True)
    else:
        from .outage_env import OutageEnv
        env=OutageEnv(a.family or 'hidden_turn_outage')
    torch.set_num_threads(1);model=PPO.load(path/'model.zip',device='cpu');agent=RecoveryAgent(model);obs,_=env.reset(seed=a.seed)
    for _ in range(env.max_steps):
        action=agent.act(obs,env.estimated_pos,env.control_goal if hasattr(env,'control_goal') else env.goal,env.frame,env.sensor_age);obs,_,term,trunc,info=env.step(action)
        if term or trunc:break
    atomic_json(a.out,dict(selected_model=path.name,path=[p.tolist() for p in env.path],seed=a.seed,**info));print(json.dumps(dict(selected_model=path.name,**info)));env.close()
if __name__=='__main__':main()

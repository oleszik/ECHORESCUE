"""Release-only loader; pending or failed candidates cannot run as a release."""
from pathlib import Path
import json
from .mission_audit import verify_frozen

def load_mission(root=None):
    root=Path(root) if root else Path(__file__).resolve().parents[1];frozen=verify_frozen();path=root/'experiments/simulation_release_1/verdict.json'
    if not path.exists():raise ValueError('Simulation release qualification is incomplete')
    verdict=json.loads(path.read_text())
    if verdict['status']!='passed_simulation_release_gates':raise ValueError('Simulation release gates failed; retain qualified default')
    import torch
    from stable_baselines3 import PPO
    torch.set_num_threads(1);return PPO.load(root/frozen['model'],device='cpu'),dict(verdict,name='EchoRescue Simulation Release 1.0 · progress-aware V15')

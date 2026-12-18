"""Paired held-out scenes, equal training budgets, three observation ablations."""
import argparse
import json
from pathlib import Path
from echorescue_nav.training import train, evaluate, atomic_json

p = argparse.ArgumentParser()
p.add_argument('--steps', type=int, default=32768)
p.add_argument('--episodes', type=int, default=30)
p.add_argument('--seeds', type=int, nargs='+', default=[0])
p.add_argument('--root', default='runs')
a = p.parse_args()
results = []
for seed in a.seeds:
    for sensors in ('lidar', 'acoustic', 'combined'):
        run = Path(a.root) / f'{sensors}_seed{seed}'
        trained = train(run, sensors, a.steps, seed)
        print(json.dumps(trained), flush=True)
        for level in (0, 1, 2):
            for safety in (True, False):
                evaluated = evaluate(run, a.episodes, level, safety=safety)
                row = {k:v for k,v in evaluated.items() if k != 'rows'}
                row['training_seconds'] = trained['seconds']
                results.append(row)
                print(json.dumps(row), flush=True)
        atomic_json(Path(a.root) / 'comparison.json', results)

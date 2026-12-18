"""Exercise real physics, controller and sensor transport; writes measured evidence."""
import json
import time
import numpy as np
from echorescue_nav.gazebo_env import GazeboNavigationEnv
from echorescue_nav.training import atomic_json

start = time.monotonic()
env = GazeboNavigationEnv('results/world.json')
obs, info = env.reset(seed=10000)
initial = env.pos.copy()
rows = []
for i in range(30):
    action = np.array([.25, 0, .1 if i < 10 else 0])
    obs, reward, terminated, truncated, info = env.step(action)
    rows.append(dict(step=i, position=env.pos.tolist(), **info))
    if terminated or truncated:
        break
result = dict(seconds=time.monotonic()-start, initial_position=initial.tolist(),
              final_position=env.pos.tolist(), displacement=(env.pos-initial).tolist(),
              lidar_beams=len(env.scan.ranges), lidar_min=float(min(env.scan.ranges)),
              imu=env.imu.tolist(), finite_observation=bool(np.all(np.isfinite(obs))),
              steps=len(rows), rows=rows)
atomic_json('results/gazebo_smoke.json', result)
print(json.dumps(result, indent=2))
env.close()
assert result['finite_observation']
assert result['lidar_beams'] == 240
assert result['displacement'][0] > .2

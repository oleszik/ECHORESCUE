"""PPO training and atomic, validated recovery from complete checkpoints."""
import json
import os
import time
from pathlib import Path
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv
from .env import NavigationEnv


def atomic_json(path, value):
    path = Path(path)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, indent=2))
    os.replace(temp, path)


def recover(run, env=None):
    errors = []
    for path in sorted(Path(run).glob("checkpoint_*.zip"), reverse=True):
        try:
            meta = json.loads(path.with_suffix(".json").read_text())
            model = PPO.load(path, env=env, device="cpu")
            if model.num_timesteps != meta["steps"]:
                raise ValueError("checkpoint and metadata disagree")
            return model, meta
        except Exception as exc:
            errors.append(f"{path.name}: {exc}")
    if errors:
        raise RuntimeError("No valid checkpoint: " + "; ".join(errors))
    return None, None


class Checkpoints(BaseCallback):
    def __init__(self, run, config, interval=8192):
        super().__init__()
        self.run, self.config, self.interval = Path(run), config, interval
        self.last = 0

    def save(self):
        stem = self.run / f"checkpoint_{self.num_timesteps:012d}"
        temp = self.run / "pending.zip"
        self.model.save(temp)
        os.replace(temp, stem.with_suffix(".zip"))
        atomic_json(stem.with_suffix(".json"), dict(steps=self.num_timesteps, config=self.config))
        self.last = self.num_timesteps

    def _on_step(self):
        infos = self.locals.get("infos", [])
        for info in infos:
            if "episode" in info:
                for key in ("success", "collision", "difficulty", "interventions"):
                    self.logger.record("navigation/" + key, info[key])
        return True

    def _on_rollout_start(self):
        # On-policy checkpoint at the next rollout boundary after PPO optimization.
        if self.num_timesteps - self.last >= self.interval:
            self.save()

    def _on_training_end(self):
        self.save()


def train(run, sensors="combined", steps=32768, seed=0, safety=True):
    run = Path(run)
    run.mkdir(parents=True, exist_ok=True)
    config = dict(sensors=sensors, seed=seed, safety=safety, backend="cpu-surrogate-v1",
                  observation_version=1, curriculum_interval=2500)
    config_path = run / "config.json"
    if config_path.exists() and json.loads(config_path.read_text()) != config:
        raise ValueError("Run configuration mismatch; use a separate directory")
    atomic_json(config_path, config)
    torch.set_num_threads(2)
    session = time.time_ns()
    factories = [lambda i=i: Monitor(NavigationEnv(sensors=sensors, safety=safety),
                                      str(run / f"episodes_{i}_session{session}.csv"),
                                      info_keywords=("success", "collision", "difficulty", "interventions"),
                                      override_existing=True) for i in range(4)]
    env = DummyVecEnv(factories)
    model, meta = recover(run, env)
    resumed = model is not None
    if resumed:
        for e in env.envs:
            e.unwrapped.training_steps = meta["steps"] // env.num_envs
    else:
        model = PPO("MlpPolicy", env, seed=seed, device="cpu", n_steps=256,
                    batch_size=128, n_epochs=5, learning_rate=3e-4, gamma=.99,
                    policy_kwargs=dict(net_arch=[64, 64]), tensorboard_log=str(run / "tensorboard"), verbose=0)
    model.tensorboard_log = str(run / "tensorboard")
    before = model.num_timesteps
    remaining = max(0, steps - before)
    started = time.monotonic()
    if remaining:
        model.learn(total_timesteps=remaining, reset_num_timesteps=False,
                    callback=Checkpoints(run, config), tb_log_name="PPO", progress_bar=False)
    result = dict(steps=model.num_timesteps, previous_steps=before, resumed=resumed,
                  requested_total=steps, seconds=time.monotonic() - started, config=config)
    atomic_json(run / "training.json", result)
    env.close()
    return result


def evaluate(run, episodes=30, difficulty=1, seed=10000, safety=None):
    model, meta = recover(run)
    if model is None:
        raise ValueError(f"No checkpoints in {run}")
    cfg = meta["config"]
    env = NavigationEnv(sensors=cfg["sensors"], difficulty=difficulty,
                        safety=cfg["safety"] if safety is None else safety)
    rows = []
    start = time.monotonic()
    for i in range(episodes):
        obs, _ = env.reset(seed=seed + i)
        done, total = False, 0.
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, term, trunc, info = env.step(action)
            total += reward
            done = term or trunc
        rows.append(dict(seed=seed + i, reward=total, **info))
    result = dict(config=cfg, model_steps=meta["steps"], difficulty=difficulty,
                  safety=env.safety, episodes=episodes, seconds=time.monotonic() - start,
                  success_rate=float(np.mean([r["success"] for r in rows])),
                  collision_rate=float(np.mean([r["collision"] for r in rows])),
                  mean_reward=float(np.mean([r["reward"] for r in rows])),
                  mean_steps=float(np.mean([r["steps"] for r in rows])), rows=rows)
    atomic_json(Path(run) / f"evaluation_level{difficulty}_safety{int(env.safety)}.json", result)
    env.close()
    return result


def train_gazebo(run, world_metadata, steps=1024, seed=0, sensors="combined"):
    """Opt-in physical backend. A paused lab world must already be running."""
    import hashlib
    from .gazebo_env import GazeboNavigationEnv
    run = Path(run)
    run.mkdir(parents=True, exist_ok=True)
    config = dict(sensors=sensors, seed=seed, backend="gazebo-jetty-v1", safety=True,
                  scene_sha256=hashlib.sha256(Path(world_metadata).read_bytes()).hexdigest())
    path = run / 'config.json'
    if path.exists() and json.loads(path.read_text()) != config:
        raise ValueError('Run configuration mismatch')
    atomic_json(path, config)
    torch.set_num_threads(2)
    env = Monitor(GazeboNavigationEnv(world_metadata, sensors=sensors), str(run/f'episodes_session{time.time_ns()}.csv'),
                  info_keywords=('success','collision','difficulty','interventions'), override_existing=True)
    model, meta = recover(run, env)
    resumed = model is not None
    if model is None:
        model = PPO('MlpPolicy',env,device='cpu',seed=seed,n_steps=64,batch_size=32,n_epochs=3,
                    policy_kwargs=dict(net_arch=[64,64]),tensorboard_log=str(run/'tensorboard'),verbose=0)
    model.tensorboard_log = str(run / "tensorboard")
    before = model.num_timesteps
    started = time.monotonic()
    if steps > before:
        model.learn(total_timesteps=steps-before,reset_num_timesteps=False,
                    callback=Checkpoints(run,config,interval=256),tb_log_name='PPO')
    result = dict(steps=model.num_timesteps,previous_steps=before,resumed=resumed,
                  seconds=time.monotonic()-started,config=config)
    atomic_json(run/'training.json',result)
    env.close()
    return result

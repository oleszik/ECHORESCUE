import argparse
import json
from pathlib import Path


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="command", required=True)
    t = sub.add_parser("train")
    t.add_argument("--run", required=True)
    t.add_argument("--backend", choices=["cpu", "gazebo"], default="cpu")
    t.add_argument("--world-metadata", default="results/world.json")
    t.add_argument("--sensors", choices=["lidar", "acoustic", "combined"], default="combined")
    t.add_argument("--steps", type=int, default=32768, help="target total transitions, including resumed steps")
    t.add_argument("--seed", type=int, default=0)
    e = sub.add_parser("evaluate")
    e.add_argument("--run", required=True)
    e.add_argument("--episodes", type=int, default=30)
    e.add_argument("--difficulty", type=int, choices=range(4), default=1)
    e.add_argument("--no-safety", action="store_true")
    v = sub.add_parser("visualize")
    v.add_argument("--run", required=True)
    v.add_argument("--seed", type=int, default=10000)
    v.add_argument("--difficulty", type=int, default=1)
    v.add_argument("--out", default="trajectory.png")
    w = sub.add_parser("world")
    w.add_argument("--seed", type=int, default=10000)
    w.add_argument("--difficulty", type=int, default=1)
    w.add_argument("--out", default="world.sdf")
    a = p.parse_args()
    if a.command == "train":
        from .training import train
        if a.backend == "gazebo":
            from .training import train_gazebo
            result = train_gazebo(a.run, a.world_metadata, a.steps, a.seed, a.sensors)
        else:
            result = train(a.run, a.sensors, a.steps, a.seed)
    elif a.command == "evaluate":
        from .training import evaluate
        result = evaluate(a.run, a.episodes, a.difficulty, safety=False if a.no_safety else None)
        result = {k: v for k, v in result.items() if k != "rows"}
    elif a.command == "world":
        from .gazebo import generate
        result = generate(a.out, a.seed, a.difficulty)
    else:
        from .training import recover
        from .env import NavigationEnv
        from .visualize import frame
        model, meta = recover(a.run)
        env = NavigationEnv(sensors=meta["config"]["sensors"], difficulty=a.difficulty)
        obs, _ = env.reset(seed=a.seed)
        for _ in range(env.max_steps):
            action, _ = model.predict(obs, deterministic=True)
            obs, _, term, trunc, _ = env.step(action)
            if term or trunc:
                break
        frame(env, a.out)
        result = dict(image=str(Path(a.out).resolve()))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()

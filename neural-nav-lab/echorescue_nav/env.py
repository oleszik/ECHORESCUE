"""CPU 3D navigation: velocity-servo surrogate, not a rotor dynamics simulator."""
import gymnasium as gym
from gymnasium import spaces
import numpy as np
from .geometry import directions, raycast, room_boxes, swept_collision
from .safety import SafetyController


class NavigationEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 10}

    def __init__(self, sensors="combined", difficulty=None, safety=True, render_mode=None):
        if sensors not in ("lidar", "acoustic", "combined"):
            raise ValueError(sensors)
        self.sensors, self.fixed_difficulty = sensors, difficulty
        self.safety, self.render_mode = safety, render_mode
        self.training_steps = 0
        self.lidar_rays = directions()
        self.acoustic_rays = directions(8, 3)
        # Acoustic cones: center plus four directions offset by ~12 degrees.
        rng = np.random.default_rng(451)
        spread = self.acoustic_rays[:, None, :] + rng.normal(0, .12, (24, 5, 3))
        self.cone_rays = spread / np.linalg.norm(spread, axis=2, keepdims=True)
        self.action_space = spaces.Box(-1., 1., (3,), np.float32)
        # Relative target (localization assumption), velocity, specific force, sensor blocks.
        self.observation_space = spaces.Box(-1., 1., (9 + 48 + 72,), np.float32)
        self.shield = SafetyController()
        self.dt, self.radius, self.max_steps = .1, .22, 240
        self.size = np.array([10., 10., 4.])
        self.closed = True

    @property
    def level(self):
        return int(self.fixed_difficulty if self.fixed_difficulty is not None else min(3, self.training_steps // 2500))

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if options and "difficulty" in options:
            self.fixed_difficulty = int(np.clip(options["difficulty"], 0, 3))
        level = self.level
        self.pos = np.array([1., self.np_random.uniform(1, 9), self.np_random.uniform(.7, 3.3)])
        self.goal = np.array([self.np_random.uniform(4, 5.5 + level),
                              self.np_random.uniform(1, 9), self.np_random.uniform(.7, 3.3)])
        obstacles = []
        for _ in range([0, 4, 8, 14][level]):
            for _ in range(100):
                center = self.np_random.uniform([2, .5, .5], [9, 9.5, 3.5])
                half = self.np_random.uniform(.2, .65, 3)
                box = np.array([center - half, center + half])
                if not any(np.all((p >= box[0] - .7) & (p <= box[1] + .7)) for p in (self.pos, self.goal)):
                    obstacles.append(box)
                    break
        self.boxes = np.concatenate((room_boxes(self.size), np.array(obstacles).reshape(-1, 2, 3)))
        self.reflectivity = self.np_random.uniform(.4, .95)
        self.velocity, self.accel = np.zeros(3), np.zeros(3)
        self.wind = self.np_random.normal(0, .025 * level, 3)
        self.steps, self.interventions, self.closed = 0, 0, False
        self.path = [self.pos.copy()]
        return self._observe(), self._info()

    def _observe(self):
        rng = self.np_random
        self.lidar = raycast(self.pos, self.lidar_rays, self.boxes)
        noisy_lidar = np.clip(self.lidar + rng.normal(0, .015, 48), 0, 10)
        noisy_lidar[rng.random(48) < .005 * self.level] = 10
        self.lidar = noisy_lidar.copy()
        # Finite cone first returns; attenuation, dropout, quantized time of flight.
        true_echo = raycast(self.pos, self.cone_rays.reshape(-1, 3), self.boxes, 6.).reshape(24, 5).min(axis=1)
        echo = np.clip(true_echo + rng.normal(0, .03 + .01 * self.level, 24), 0, 6)
        tof = np.round((2 * echo / 343.) / .00005) * .00005
        amplitude = self.reflectivity * np.exp(-.08 * echo) / (1 + echo ** 2)
        dropped = (rng.random(24) < (.02 + .015 * self.level)) | (true_echo >= 6)
        echo[dropped], tof[dropped], amplitude[dropped] = 6, 2 * 6 / 343, 0
        acoustic = np.concatenate((echo / 6, tof / (12 / 343), amplitude))
        self.acoustic_ranges = echo
        self.imu = self.accel + np.array([0, 0, 9.81]) + rng.normal(0, .02, 3)
        obs = np.concatenate(((self.goal - self.pos) / 10, self.velocity / 2,
                              (self.imu - [0, 0, 9.81]) / 12,
                              noisy_lidar / 10 if self.sensors != "acoustic" else np.zeros(48),
                              acoustic if self.sensors != "lidar" else np.zeros(72)))
        return np.clip(obs, -1, 1).astype(np.float32)

    def step(self, action):
        if self.closed:
            raise RuntimeError("reset required after terminal step")
        action = np.asarray(action, dtype=float)
        if action.shape != (3,):
            raise ValueError("action must have shape (3,)")
        intervened = False
        if self.safety:
            # Shield uses only the active sensor configuration, never hidden LiDAR.
            if self.sensors == "acoustic":
                ranges, rays = self.acoustic_ranges, self.acoustic_rays
            else:
                ranges, rays = self.lidar, self.lidar_rays
            action, intervened = self.shield.filter(action, self.velocity, ranges, rays)
        elif not np.all(np.isfinite(action)):
            action = np.zeros(3)
        action = np.clip(action, -1, 1)
        old_distance = np.linalg.norm(self.goal - self.pos)
        self.accel = np.clip((action * 1.5 - self.velocity) / .35 + self.wind, -3, 3)
        self.velocity = np.clip(self.velocity + self.accel * self.dt, -1.5, 1.5)
        next_pos = self.pos + self.velocity * self.dt
        collision = swept_collision(self.pos, next_pos, self.boxes, self.radius)
        self.pos = next_pos
        self.path.append(self.pos.copy())
        self.steps += 1
        self.training_steps += 1
        self.interventions += int(intervened)
        distance = np.linalg.norm(self.goal - self.pos)
        success = bool(distance < .45 and not collision)
        terminated = bool(collision or success)
        truncated = bool(self.steps >= self.max_steps and not terminated)
        reward = 4 * (old_distance - distance) - .015 - .005 * np.dot(action, action) - .02 * intervened
        reward += 15 * success - 15 * collision
        self.closed = terminated or truncated
        obs = self._observe()
        return obs, float(reward), terminated, truncated, self._info(success, collision)

    def _info(self, success=False, collision=False):
        return dict(success=success, collision=collision, difficulty=self.level,
                    distance=float(np.linalg.norm(self.goal - self.pos)), interventions=self.interventions,
                    steps=self.steps)

    def render(self):
        from .visualize import frame
        return frame(self)

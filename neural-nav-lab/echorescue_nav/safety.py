"""Independent model-free command shield; has no access to goal or world map."""
import numpy as np


class SafetyController:
    def __init__(self, radius=.22, margin=.16, deceleration=3.):
        self.radius, self.margin, self.deceleration = radius, margin, deceleration

    def filter(self, command, velocity, ranges, rays, age=0.):
        command = np.asarray(command, dtype=float)
        if (not np.all(np.isfinite(command)) or not np.all(np.isfinite(ranges))
                or not np.all(np.isfinite(velocity)) or not np.isfinite(age)
                or np.any(np.asarray(ranges) < 0) or age > .25 or age < 0):
            return np.zeros(3), True
        command = np.clip(command, -1, 1)
        speed = np.linalg.norm(velocity)
        threshold = self.radius + self.margin + speed * .15 + speed ** 2 / (2 * self.deceleration)
        # Remove components into close surfaces. Multiple passes handle corners.
        result = command.copy()
        for _ in range(3):
            for ray, distance in zip(np.asarray(rays)[np.asarray(ranges) < threshold], np.asarray(ranges)[np.asarray(ranges) < threshold]):
                approach = np.dot(result, ray)
                if distance < threshold and approach > 0:
                    result -= approach * ray
        return result, bool(np.linalg.norm(result - command) > 1e-6)

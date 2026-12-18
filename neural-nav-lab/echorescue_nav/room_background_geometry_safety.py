"""Structural classification with object-owned, multi-scan retirement evidence."""
from types import SimpleNamespace

import numpy as np

from .room_background_surfaces_memory import SurfaceReferenceMemory
from .room_face_strict_safety import StrictFaceBackgroundShield


class GeometryBackgroundShield(StrictFaceBackgroundShield):
    """Keep live risks active even when their returns align with a wall."""

    def __init__(self, env):
        super().__init__(env)
        # Keep the original interpolated references for the geometry diagnostic.
        self.background = SurfaceReferenceMemory()

    def structural_surface(self, q, states, stamp, patch):
        if not states or len(patch) < 4 or any(state.moving for state in states):
            return False
        for track in self.tracker.tracks:
            if getattr(track, "surface_motion", False):
                if np.linalg.norm(track.centre[:2] - q.centre[:2]) < .45:
                    return False
        supported = [
            self.provisional_bank.wall_supported(
                SimpleNamespace(centre=point, half=states[0].half),
                self.tracker.segments,
                stamp,
            )
            for point in patch
        ]
        return bool(np.mean(supported) >= .90)

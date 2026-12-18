"""Only unobserved, object-owned ghost patches can use face stationarity.

Visible provisional risks are restored from the robust bank before filtering.
The inherited background map is never sufficient evidence for retirement.
"""
import numpy as np
from .room_background_patches_safety import PatchBackgroundShield
from .room_face_memory import FaceEvidence


class StrictFaceBackgroundShield(PatchBackgroundShield):
    def __init__(self, env):
        super().__init__(env)
        self.face_evidence = FaceEvidence()

    def _risk_tracks(self, frame, now, position):
        risks = super()._risk_tracks(frame, now, position)
        extras = list(self.provisional_bank.emitted)
        ids = {id(q) for q in extras}
        self.background_suppressed = []
        base = [q for q in risks if id(q) not in ids]
        hit = np.isfinite(frame.ranges) & (frame.ranges > .1) & (frame.ranges < 9.9)
        points = frame.position+frame.offset+frame.rays[hit]*frame.ranges[hit, None]
        points = points[(points[:, 2] > .65) & (points[:, 2] < 3.35)]
        motion = list(base) + [q for q in self.tracker.tracks if getattr(q, 'surface_motion', False)]
        self.face_evidence.observe(points, frame.stamp, motion, frame, self.cloud_hazards)
        kept = []
        for q in extras:
            states = [s for s in self.provisional_bank.states
                      if np.linalg.norm(s.centre-q.centre) < 1e-8]
            if not q.retained or q.visible or self.suspected_motion(states):
                kept.append(q)
                continue
            patch = self.background_patches.get((float(q.stamp), tuple(float(v) for v in q.centre)), np.empty((0, 3)))
            ratio, reference = self.face_evidence.support(patch, frame.stamp-.05)
            if ratio < .9:
                kept.append(q)
                continue
            self.background_suppressed.append(dict(
                centre=q.centre.tolist(), stamp=float(q.stamp), retained=bool(q.retained),
                support_fraction=ratio, reference_mature_stamp=reference['mature'],
                reference_cutoff=float(frame.stamp-.05),
                kind='retained_surface' if q.retained else 'approved_surface',
                support_source='cached_observation' if q.retained else 'current_observation',
                surface_observation_stamp=float(q.stamp), face_evidence=reference))
        self.provisional_hypotheses = kept
        self.provisional_count = len(kept)
        self.provisional_retained_count = sum(q.retained for q in kept)
        result = base+kept
        self.confirmed_count = sum(not q.uncertain for q in result)
        self.uncertain_count = sum(q.uncertain for q in result)
        self.retained_count = sum(q.retained for q in result)
        return result

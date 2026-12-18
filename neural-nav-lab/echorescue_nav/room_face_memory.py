"""Quarantined measured face histories; cluster centroids are not evidence.

No reference is extrapolated to a second face. A compact face must retain its
normal, extent and vertical support across separate scans before use. Histories
are sensor observations, not static-map or object-class labels.
"""
from collections import deque
import numpy as np
from scipy.spatial import cKDTree


class FaceEvidence:
    def __init__(self):
        self.frames = deque(maxlen=16)
        self.last_stamp = -np.inf
        self.free_frames = deque(maxlen=16)

    def observe(self, points, stamp, risks, frame=None, hazards=()):
        if stamp <= self.last_stamp:
            return
        self.last_stamp = float(stamp)
        p = np.asarray(points).reshape(-1, 3)
        # Motion evidence invalidates old observations as well as today's scan.
        def clean(p):
            keep = np.ones(len(p), bool)
            for q in risks:
                grow = .2 + .8 * max(0., stamp - q.stamp)
                keep &= ~np.all(np.abs(p[:, :2] - q.centre[:2]) <= q.half[:2] + grow, axis=1)
            for _, cloud in hazards:
                if len(cloud) and len(p):
                    keep &= cKDTree(np.asarray(cloud)[:, :2]).query(p[:, :2])[0] >= .25
            return p[keep]
        self.frames = deque(((t, clean(v)) for t, v in self.frames
                             if stamp-t <= 2.), maxlen=16)
        self.frames.append((float(stamp), clean(p).copy()))
        if frame is not None:
            self.free_frames.append((float(stamp), (frame.position+frame.offset).copy(),
                                     cKDTree(frame.rays), frame.ranges.copy()))

    @staticmethod
    def face(points, axis):
        tangent = 1-axis
        return (len(points) >= 4 and np.ptp(points[:, 2]) >= .25
                and .12 <= np.ptp(points[:, tangent]) <= .8
                and np.std(points[:, axis]) <= .035)

    def support(self, patch, cutoff):
        p = np.asarray(patch).reshape(-1, 3)
        if len(p) < 4 or np.ptp(p[:, 2]) < .25:
            return 0., None
        for stamp, origin, tree, ranges in self.free_frames:
            # Current free-space evidence vetoes an old patch immediately;
            # the age cutoff restricts positive evidence only.
            delta = p-origin
            length = np.linalg.norm(delta, axis=1)
            if np.any(length <= .1):
                return 0., None
            angle, rays = tree.query(delta/length[:, None])
            r = ranges[rays]
            # A neighboring beam across an occlusion edge is not a ray through
            # this measured point. Bound perpendicular miss distance in metres.
            free = ((angle*length < .04) & np.isfinite(r)
                    & (r > .1) & (r < 9.9) & (r > length+.20))
            if free.any():
                return 0., None
        # A mixed cluster is not one face. Require the whole original patch to
        # fit; single-scan corners cannot inherit the history of a nearby wall.
        for axis in (0, 1):
            if not self.face(p, axis):
                continue
            tangent = 1-axis
            value = float(np.median(p[:, axis]))
            lo, hi = p[:, tangent].min(), p[:, tangent].max()
            zlo, zhi = p[:, 2].min(), p[:, 2].max()
            records = []
            for stamp, raw in self.frames:
                if stamp > cutoff+1e-8:
                    continue
                near = raw[(np.abs(raw[:, axis]-value) <= .075)
                           & (raw[:, tangent] >= lo-.10)
                           & (raw[:, tangent] <= hi+.10)
                           & (raw[:, 2] >= zlo-.12)
                           & (raw[:, 2] <= zhi+.12)]
                if not self.face(near, axis):
                    continue
                # Both ends must have actual observations; do not bridge an
                # unobserved gap or replace an old compact object with a wall.
                if (abs(near[:, tangent].min()-lo) > .10
                        or abs(near[:, tangent].max()-hi) > .10
                        or near[:, 2].min() > zlo+.12
                        or near[:, 2].max() < zhi-.12):
                    continue
                records.append((stamp, float(np.median(near[:, axis])),
                                float(np.mean([near[:, tangent].min(), near[:, tangent].max()]))))
            if len(records) < 4 or records[-1][0]-records[0][0] < .7-1e-8:
                continue
            values = np.asarray(records)
            if np.ptp(values[:, 1]) > .06 or np.ptp(values[:, 2]) > .10:
                continue
            # Evidence may not silently survive a recent unmatched observation.
            if cutoff-values[-1, 0] > .25:
                continue
            return 1., dict(axis=axis, first=float(values[0, 0]),
                            mature=float(values[-1, 0]), scans=len(records),
                            normal_span=float(np.ptp(values[:, 1])),
                            tangent_span=float(np.ptp(values[:, 2])))
        return 0., None

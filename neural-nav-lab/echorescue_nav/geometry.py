"""Vectorized ray / AABB geometry shared by sensors and swept collisions."""
import numpy as np


def directions(azimuths=16, elevations=3):
    az, el = np.meshgrid(np.linspace(-np.pi, np.pi, azimuths, endpoint=False),
                         np.linspace(-np.pi / 3, np.pi / 3, elevations))
    return np.column_stack((np.cos(el.ravel()) * np.cos(az.ravel()),
                            np.cos(el.ravel()) * np.sin(az.ravel()), np.sin(el.ravel())))


def raycast(origin, rays, boxes, max_range=10.):
    boxes = np.asarray(boxes, dtype=float).reshape(-1, 2, 3)
    if not len(boxes):
        return np.full(len(rays), max_range)
    parallel = np.abs(rays) < 1e-10
    safe = np.where(parallel, 1., rays)
    t1 = (boxes[None, :, 0] - origin) / safe[:, None, :]
    t2 = (boxes[None, :, 1] - origin) / safe[:, None, :]
    lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
    outside = (origin < boxes[:, 0]) | (origin > boxes[:, 1])
    lo = np.where(parallel[:, None, :], -np.inf, lo)
    hi = np.where(parallel[:, None, :], np.inf, hi)
    invalid = np.any(parallel[:, None, :] & outside[None, :, :], axis=2)
    near, far = lo.max(axis=2), hi.min(axis=2)
    hits = np.where((far >= np.maximum(near, 0)) & ~invalid, np.maximum(near, 0), np.inf)
    return np.minimum(hits.min(axis=1), max_range)


def swept_collision(start, end, boxes, radius=.22):
    delta = end - start
    distance = np.linalg.norm(delta)
    expanded = np.asarray(boxes) + np.array([[-radius] * 3, [radius] * 3])
    if distance < 1e-12:
        return bool(np.any(np.all((start >= expanded[:, 0]) & (start <= expanded[:, 1]), axis=1)))
    return bool(raycast(start, (delta / distance)[None], expanded, distance + 1)[0] <= distance)


def room_boxes(size):
    x, y, z = size
    return np.array([[[-.2, -.2, -.2], [x + .2, y + .2, 0]],
                     [[-.2, -.2, z], [x + .2, y + .2, z + .2]],
                     [[-.2, -.2, 0], [0, y + .2, z]],
                     [[x, -.2, 0], [x + .2, y + .2, z]],
                     [[0, -.2, 0], [x, 0, z]], [[0, y, 0], [x, y + .2, z]]])

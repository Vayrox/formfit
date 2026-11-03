"""Signed distance fields on a voxel grid for organic outer forms; marching cubes turns them into manifolds.

Distances are negative inside. Only the outer skin comes from the grid: bores, threads, jaws and seats are cut
afterwards with exact manifold booleans. Flat faces stay flat where the field is a plain plane distance, so
grid axes put such planes half way between two nodes (axis()).
"""
import math

import numpy as np
import trimesh
from skimage import measure

import meshlib as M

GRID = 0.25                     # mm per cell (0.35 left visible ripples on the blends in renders)


def smin(a, b, k):
    """Union whose concave seams get fillets about k wide (polynomial smooth minimum)."""
    h = np.clip(k - np.abs(a - b), 0.0, None) / k
    return np.minimum(a, b) - h * h * k / 4


def round_isect(a, b, r):
    """Intersection with the convex edge rounded by r."""
    qa, qb = a + r, b + r
    return np.sqrt(np.maximum(qa, 0) ** 2 + np.maximum(qb, 0) ** 2) + np.minimum(np.maximum(qa, qb), 0) - r


def chamfer_isect(a, b, c):
    """Intersection with a 45 deg chamfer of leg c on the convex edge."""
    return np.maximum(np.maximum(a, b), (a + b + c) / math.sqrt(2))


def convex_sdf(poly, x, y):
    """Distance to a convex polygon (exact inside, close outside): the farthest of its edge lines."""
    p = np.asarray(poly, float)
    if np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]) < 0:
        p = p[::-1]
    d = np.full(np.broadcast(x, y).shape, -np.inf)
    for a, b in zip(p, np.roll(p, -1, axis=0)):
        e = b - a
        n = math.hypot(*e)
        if n > 1e-9:
            d = np.maximum(d, (e[1] * (x - a[0]) - e[0] * (y - a[1])) / n)
    return d


def axis(lo, hi, plane, h=GRID):
    """Grid nodes covering lo..hi with `plane` half way between two of them."""
    k0, k1 = math.floor((lo - plane) / h) - 1, math.ceil((hi - plane) / h) + 1
    return plane + (np.arange(k0, k1 + 1) + 0.5) * h


def mesh(f, xs, ys, zs, tolerance=0.01):
    """Closed manifold of {f <= 0} sampled on the grid xs x ys x zs (all of f must be outside at the border)."""
    h = xs[1] - xs[0]
    g = np.pad(-np.asarray(f, np.float32), 1, constant_values=-5.0)
    verts, faces, _, _ = measure.marching_cubes(g, level=0.0, spacing=(h, h, h))
    verts += np.array([xs[0], ys[0], zs[0]]) - h
    t = trimesh.Trimesh(verts, faces[:, ::-1], process=True)
    if t.volume < 0:
        t.invert()
    # flat faces come out as fields of tiny triangles: merge them, nothing moves by more than `tolerance`
    return M.from_trimesh(t).simplify(tolerance)

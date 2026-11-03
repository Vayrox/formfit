"""Heightfield tools: ball offsets, smoothing, and turning a column slab into a printable mesh.

A heightfield H(x, y) on the hand grid is offset along its normal by a ball of radius d:
below the surface  -> grey erosion  with the ball's height profile,
above the surface  -> grey dilation with the same profile.
A slab {B(x,y) <= z <= T(x,y)} becomes a closed mesh by marching cubes on min(z - B, T - z).
"""
import numpy as np
from scipy import ndimage
from skimage import measure
import trimesh

import params as P

BIG = 1.0e3          # stands in for "no hand above this cell"


def ball(r, grid=P.GRID):
    n = int(np.ceil(r / grid))
    g = np.arange(-n, n + 1) * grid
    d2 = g[:, None] ** 2 + g[None, :] ** 2
    fp = d2 <= r * r + 1e-9
    st = np.where(fp, np.sqrt(np.clip(r * r - d2, 0, None)), 0.0)
    return fp, st


def below(H, d):
    """Surface d below H along its normal (lower envelope of balls hanging under H)."""
    if d <= 0:
        return H.copy()
    fp, st = ball(d)
    return ndimage.grey_erosion(H, footprint=fp, structure=st, mode="nearest")


def above(H, d):
    if d <= 0:
        return H.copy()
    fp, st = ball(d)
    return ndimage.grey_dilation(H, footprint=fp, structure=st, mode="nearest")


def smooth_from_below(H, r):
    """Grey opening with a ball: the surface a ball of radius r can touch from below. Removes ridges
    narrower than the ball (gaps between fingers) and never rises above H."""
    return above(below(H, r), r)


def soften(H, sigma, up=0.05, down=0.1):
    """Gaussian of sigma mm over the cells that hold a surface, kept within `up` above and `down` below H: takes the
    flat facets the ball offsets leave on the grid off the smooth parts, and leaves creases (and the clearance to
    the skin) where they were."""
    ok = H < BIG / 2
    w = ndimage.gaussian_filter(ok.astype(float), sigma / P.GRID, mode="nearest")
    s = ndimage.gaussian_filter(np.where(ok, H, 0.0), sigma / P.GRID, mode="nearest")
    return np.where(ok, np.clip(s / np.maximum(w, 1e-9), H - down, H + up), H)


def round_min(a, b, r):
    """Intersection of two fields that are > 0 inside, its edge rounded by r (marching cubes saws sharp edges that
    run across the grid into teeth; a rounded one it follows)."""
    if r <= 0:
        return np.minimum(a, b)
    qa, qb = np.maximum(r - a, 0), np.maximum(r - b, 0)
    return r - np.sqrt(qa * qa + qb * qb) - np.minimum(np.maximum(r - a, r - b), 0)


def slab_mesh(B, T, xs, ys, z_lo, z_hi, dz=0.4, min_t=0.05, cut=None, edge_r=0.0):
    """Closed mesh of {B <= z <= T} over the grid (B, T in hand-frame z; BIG = empty). cut: a plan field in mm,
    > 0 inside: the slab ends where it runs out, in an upright wall that follows it smoothly between the cells.
    edge_r rounds the slab's edges."""
    zs = np.arange(z_lo - 2 * dz, z_hi + 2 * dz, dz)
    Bc = np.where(np.isfinite(B), B, BIG).astype(np.float32)
    Tc = np.where(np.isfinite(T), T, -BIG).astype(np.float32)
    empty = Tc - Bc < min_t
    Bc[empty], Tc[empty] = BIG, -BIG

    def slope_norm(H):
        # heights become distances across a sloped face, so the min of two of them (and the rounding) meets where
        # the faces meet; with raw heights a steep face's edge came out in teeth
        g = np.hypot(*np.gradient(np.where(np.abs(H) < BIG / 2, H, np.nan), P.GRID))
        return np.sqrt(1 + np.where(np.isfinite(g), np.minimum(g, 10.0), 0.0) ** 2).astype(np.float32)[:, :, None]

    f = round_min((zs[None, None, :] - Bc[:, :, None]) / slope_norm(Bc),
                  (Tc[:, :, None] - zs[None, None, :]) / slope_norm(Tc), edge_r)
    if cut is not None:
        f = round_min(f, cut.astype(np.float32)[:, :, None], edge_r)
    f = np.clip(f, -5.0, 5.0)
    f = np.pad(f, 1, constant_values=-5.0)
    verts, faces, _, _ = measure.marching_cubes(f, level=0.0, spacing=(P.GRID, P.GRID, dz))
    verts -= np.array([P.GRID, P.GRID, dz])
    verts += np.array([xs[0], ys[0], zs[0]])
    m = trimesh.Trimesh(verts, faces[:, ::-1], process=True)
    if m.volume < 0:
        m.invert()
    return m


def funnel(H, slope, r_max):
    """Lower envelope of cones standing on H: every pit gets walls no steeper than `slope`
    (rise per mm), so a fingertip that lands a little off still slides into its pocket."""
    n = int(np.ceil(r_max / P.GRID))
    g = np.arange(-n, n + 1) * P.GRID
    d = np.sqrt(g[:, None] ** 2 + g[None, :] ** 2)
    fp = d <= r_max + 1e-9
    return ndimage.grey_erosion(H, footprint=fp, structure=np.where(fp, -slope * d, 0.0), mode="nearest")


def smooth_from_below_x(H, r):
    """Opening with a disk rolled along x only: rounds creases that run across the arm (the wrist
    crease, the end of the scan) without touching the shape across it. Never rises above H."""
    n = int(np.ceil(r / P.GRID))
    g = np.arange(-n, n + 1) * P.GRID
    fp = np.ones((2 * n + 1, 1), bool)
    st = np.sqrt(np.clip(r * r - g ** 2, 0, None))[:, None]
    lo = ndimage.grey_erosion(H, footprint=fp, structure=st, mode="nearest")
    return ndimage.grey_dilation(lo, footprint=fp, structure=st, mode="nearest")

"""Mesh building blocks on manifold3d: profiles, extrusions, threads, rosette teeth, knobs.

Everything is a manifold3d.Manifold in mm. Threads, rosettes and knobs are built around +Z.
"""
import math

import manifold3d as mf
import numpy as np
import trimesh


# ---------------- conversion ----------------
def to_manifold(V, F):
    m = mf.Manifold(mf.Mesh(vert_properties=np.asarray(V, np.float32), tri_verts=np.asarray(F, np.uint32)))
    if m.status() != mf.Error.NoError:
        raise RuntimeError(f"not a manifold: {m.status()}")
    return m


def from_trimesh(t, keep_largest=False):
    t = t.copy()
    t.merge_vertices()
    if keep_largest:
        t = max(t.split(only_watertight=False), key=lambda p: len(p.faces))
    if t.volume < 0:
        t.invert()
    return to_manifold(t.vertices, t.faces)


def to_trimesh(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False)


def check_closed(t, what):
    """Refuse a mesh a slicer can't trust: every edge in exactly two faces, all wound the same way.
    The v3 mount kept one open flap in its bore, and Bambu Studio sliced the layer it crossed with the
    knob hole solid and the plate around it empty (2026-10-28)."""
    if not (len(t.faces) and t.is_watertight and t.is_winding_consistent):
        _, n = np.unique(np.sort(t.edges, axis=1), axis=0, return_counts=True)
        raise RuntimeError(f"{what}: not a closed mesh, {(n != 2).sum()} edges not in exactly two faces")


def export(m, path):
    """STL of the closed solids only. Booleans on coincident faces leave zero-area slivers and open flaps,
    which come apart or fold when a slicer merges vertices by position: keep such faces apart in the CAD,
    this drops the slivers and refuses anything else."""
    t = to_trimesh(m.simplify(1e-3))
    t.merge_vertices()
    parts = [p for p in t.split(only_watertight=False) if p.is_watertight and abs(p.volume) > 1e-3]
    vol = sum(p.volume for p in parts)
    if abs(vol - m.volume()) > 1e-3 * m.volume() + 0.1:
        raise RuntimeError(f"{path.name}: closed parts hold {vol:.1f} of {m.volume():.1f} mm3")
    t = trimesh.util.concatenate(parts)
    t.merge_vertices()
    check_closed(t, path.name)
    t.export(str(path))


def transform(m, R=np.eye(3), t=(0, 0, 0)):
    A = np.zeros((3, 4))
    A[:, :3] = R
    A[:, 3] = t
    return m.transform(A)


def rot_z(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def rot_x(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])


def rot_y(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])


def union(parts):
    parts = [p for p in parts if p is not None and not p.is_empty()]
    return mf.Manifold.batch_boolean(parts, mf.OpType.Add)


# ---------------- 2D profiles ----------------
def section(*polys):
    return mf.CrossSection([np.asarray(p, float) for p in polys], mf.FillRule.EvenOdd)


def circle(r, n=96, center=(0, 0)):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.c_[center[0] + r * np.cos(a), center[1] + r * np.sin(a)]


def ngon(inradius, n, center=(0, 0)):
    """Regular n-gon given by its inradius, one corner on +x."""
    return circle(inradius / math.cos(math.pi / n), n, center)


def rounded_rect(w, h, r, n=10, center=(0, 0)):
    cx, cy = center
    r = min(r, w / 2 - 1e-6, h / 2 - 1e-6)
    pts = []
    for (sx, sy, a0) in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
        ox, oy = cx + sx * (w / 2 - r), cy + sy * (h / 2 - r)
        for k in range(n + 1):
            a = math.radians(a0 + 90 * k / n)
            pts.append((ox + r * math.cos(a), oy + r * math.sin(a)))
    return np.array(pts)


def slot2d(length, width, n=12, center=(0, 0), angle=0.0):
    """Stadium (rounded slot) along x, rotated by angle (deg)."""
    p = rounded_rect(length, width, width / 2 - 1e-3, n=n)
    a = math.radians(angle)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return p @ R.T + np.asarray(center)


# ---------------- extrusions in any axis ----------------
def extrude_z(poly_xy, z0, z1, *more):
    return mf.Manifold.extrude(section(poly_xy, *more), z1 - z0).translate((0, 0, z0))


def extrude_y(poly_xz, y0, y1, *more):
    """Profile given as (x, z) points, extruded along y from y0 to y1."""
    m = mf.Manifold.extrude(section(poly_xz, *more), y1 - y0)       # (a, b, t)
    return transform(m, rot_x(90), (0, y1, 0))                         # -> (a, y1 - t, b)


def extrude_x(poly_yz, x0, x1, *more):
    """Profile given as (y, z) points, extruded along x from x0 to x1."""
    m = mf.Manifold.extrude(section(poly_yz, *more), x1 - x0)       # (a, b, t)
    R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)           # -> (t, a, b)
    return transform(m, R, (x0, 0, 0))


def revolve(profile_rz, n=128):
    """Profile given as (r, z) points (r >= 0), revolved around +Z."""
    return mf.Manifold.revolve(section(profile_rz), n)


# ---------------- closed surfaces with a radius field (threads) ----------------
def radial_solid(r_of, z0, z1, n_theta=144, n_z=200):
    """Closed solid around +Z: radius r_of(theta[None, :], z[:, None]) between z0 and z1, flat caps."""
    th = np.linspace(0, 2 * np.pi, n_theta, endpoint=False)
    zs = np.linspace(z0, z1, n_z)
    R = np.broadcast_to(r_of(th[None, :], zs[:, None]), (n_z, n_theta))
    X = R * np.cos(th)[None, :]
    Y = R * np.sin(th)[None, :]
    Z = np.broadcast_to(zs[:, None], (n_z, n_theta))
    V = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
    idx = np.arange(n_z * n_theta).reshape(n_z, n_theta)
    a = idx[:-1, :]
    b = np.roll(idx[:-1, :], -1, axis=1)
    c = idx[1:, :]
    d = np.roll(idx[1:, :], -1, axis=1)
    F = np.r_[np.c_[a.ravel(), b.ravel(), d.ravel()], np.c_[a.ravel(), d.ravel(), c.ravel()]]
    c0 = len(V)
    c1 = c0 + 1
    V = np.r_[V, [[0, 0, z0], [0, 0, z1]]]
    ring0 = idx[0]
    ring1 = idx[-1]
    F = np.r_[F, np.c_[np.full(n_theta, c0), np.roll(ring0, -1), ring0],
              np.c_[np.full(n_theta, c1), ring1, np.roll(ring1, -1)]]
    t = trimesh.Trimesh(V, F, process=False)
    if t.volume < 0:
        F = F[:, ::-1]
    return to_manifold(V, F)


def thread_profile(u):
    """ISO-like 60 deg trapezoid: u = position within one pitch; 0 at the root, 1 at the crest."""
    crest, root = 0.125, 0.25
    flank = (1 - crest - root) / 2
    u = np.mod(u, 1.0)
    out = np.zeros_like(u)
    up = (u >= root) & (u < root + flank)
    out[up] = (u[up] - root) / flank
    top = (u >= root + flank) & (u < root + flank + crest)
    out[top] = 1.0
    dn = u >= root + flank + crest
    out[dn] = 1 - (u[dn] - root - flank - crest) / flank
    return out


def thread_depth(pitch):
    return 0.541 * pitch


def threaded_rod(d_major, pitch, z0, z1, chamfer=(True, True), n_theta=96):
    """External thread (right hand) from z0 to z1, 45 deg lead-in chamfers at the chosen ends."""
    depth = thread_depth(pitch)
    r_min = d_major / 2 - depth

    def r_of(th, z):
        r = r_min + depth * thread_profile((z - pitch * th / (2 * np.pi)) / pitch)
        if chamfer[0]:
            r = np.minimum(r, r_min + 0.3 + (z - z0))
        if chamfer[1]:
            r = np.minimum(r, r_min + 0.3 + (z1 - z))
        return r

    n_z = int(max(40, (z1 - z0) / pitch * 16))
    return radial_solid(r_of, z0, z1, n_theta=n_theta, n_z=n_z)


def thread_hole(d_major, pitch, z0, z1, clearance=0.25, sink=(1.0, 0.0)):
    """Cutter for a printed internal thread that takes a printed threaded_rod of the same size.
    sink = 45 deg countersink depth at the z0 / z1 ends (lead-in for the bolt)."""
    depth = thread_depth(pitch)
    r_min = d_major / 2 - depth + clearance
    r_maj = d_major / 2 + clearance

    def r_of(th, z):
        r = r_min + depth * thread_profile((z - pitch * th / (2 * np.pi)) / pitch)
        if sink[0] > 0:
            r = np.maximum(r, r_maj + sink[0] - (z - z0))
        if sink[1] > 0:
            r = np.maximum(r, r_maj + sink[1] - (z1 - z))
        return r

    n_z = int(max(40, (z1 - z0) / pitch * 16))
    return radial_solid(r_of, z0, z1, n_theta=96, n_z=n_z)


# ---------------- rosette (Hirth-style radial face teeth) ----------------
def rosette(r_in, r_out, n_teeth, H, z_root, up=True, t_tip=0.35, t_root=0.15, base=1.0, phase=0.0,
            steps_flank=8):
    """Ring of radial face teeth between r_in and r_out.

    The teeth rise H above the root plane z_root (up=True) or hang H below it (up=False). Tips are cut
    flat by t_tip and roots filled by t_root, so two mating rosettes bear on their flanks, not tip on
    root. `base` adds solid on the other side of the root plane so the ring fuses with its part.
    phase is in teeth: a mating pair needs phases that differ by 0.5."""
    a = t_root / (2 * H)
    b = t_tip / (2 * H)
    one = np.r_[np.linspace(a, 0.5 - b, steps_flank + 1), np.linspace(0.5 + b, 1 - a, steps_flank + 1)]
    w = (np.arange(n_teeth)[:, None] + one[None, :]).ravel()
    th = 2 * np.pi * (w + phase) / n_teeth
    tri = 1 - np.abs(2 * np.mod(w, 1.0) - 1)
    s = np.clip(tri * H, t_root, H - t_tip)
    sgn = 1.0 if up else -1.0
    top = z_root + sgn * s
    z_base = z_root - sgn * base
    n = len(th)
    ci, si = np.cos(th), np.sin(th)
    V = np.r_[np.c_[r_in * ci, r_in * si, top], np.c_[r_out * ci, r_out * si, top],
              np.c_[r_in * ci, r_in * si, np.full(n, z_base)], np.c_[r_out * ci, r_out * si, np.full(n, z_base)]]
    i = np.arange(n)
    j = (i + 1) % n
    IT, OT, IB, OB = 0, n, 2 * n, 3 * n
    F = np.vstack([np.c_[IT + i, OT + i, OT + j], np.c_[IT + i, OT + j, IT + j],
                   np.c_[IB + i, IB + j, OB + j], np.c_[IB + i, OB + j, OB + i],
                   np.c_[OT + i, OB + i, OB + j], np.c_[OT + i, OB + j, OT + j],
                   np.c_[IT + i, IT + j, IB + j], np.c_[IT + i, IB + j, IB + i]])
    t = trimesh.Trimesh(V, F, process=False)
    if t.volume < 0:
        F = F[:, ::-1]
    return to_manifold(V, F)


# ---------------- simple solids ----------------
def cyl(r, z0, z1, n=96, center=(0, 0)):
    return mf.Manifold.cylinder(z1 - z0, r, r, n).translate((center[0], center[1], z0))


def cone(r0, r1, z0, z1, n=96, center=(0, 0)):
    return mf.Manifold.cylinder(z1 - z0, r0, r1, n).translate((center[0], center[1], z0))


def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def knob(r, z0, z1, n_scallops=10, scallop_r=3.5, chamfer=1.5, n=160):
    """Round knob with finger scallops and chamfered edges (axis +Z)."""
    c = chamfer
    body = revolve([(0, z0), (r - c, z0), (r, z0 + c), (r, z1 - c), (r - c, z1), (0, z1)], n)
    cuts = []
    for k in range(n_scallops):
        a = 2 * math.pi * (k + 0.5) / n_scallops
        cuts.append(cyl(scallop_r, z0 - 1, z1 + 1, n=48, center=(r * math.cos(a), r * math.sin(a))))
    return body - union(cuts)

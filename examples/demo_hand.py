"""A made-up hand scan for trying FormFit without a scanner (and for the tests on Windows and macOS).

python examples/demo_hand.py [out.stl] [--side left|right] [--cut [X]] [--unit mm|cm|m] [--texture]

A relaxed adult hand built from rounded tubes and capsules: 150 mm of forearm that stops open like a real scan, or
with --cut a hand that ends in a flat cut at the wrist (as the brief's evaluator scan does; formfit then models the
forearm). --cut X puts the cut X mm along the hand instead (-120: on the forearm, as a closed export would). It comes
out turned and moved like a scanner's coordinates, in the unit asked for, so formfit has to find everything itself.
--texture writes it as a colour scan comes (out.obj, .glb or .ply): cut into texture charts, every point on a seam
stored once per chart.
"""
import argparse
import math
from pathlib import Path

import numpy as np
import trimesh
from skimage import measure

H = 1.0                                 # grid step, mm
FOREARM_TO = -150.0                     # where the "scan" stops on the forearm
WRIST_CUT = -12.0                       # --cut: the flat end, just behind where the wrist blends into the palm
# fingers from the index (next to the thumb, at -y on a left hand) to the little finger:
# knuckle (x, y, z), segment lengths, radii at the joints, how far each segment points down (deg)
FINGERS = [((88.0, -27.0, -2.0), (42.0, 25.0, 21.0), (9.3, 8.6, 7.9, 7.2), (12.0, 38.0, 60.0)),
           ((91.0, -8.5, -1.0), (46.0, 28.0, 22.0), (9.6, 8.9, 8.1, 7.4), (10.0, 36.0, 58.0)),
           ((89.0, 10.0, -2.0), (43.0, 27.0, 21.0), (9.1, 8.4, 7.8, 7.1), (13.0, 40.0, 62.0)),
           ((82.0, 27.0, -4.0), (33.0, 20.0, 19.0), (8.1, 7.5, 7.0, 6.5), (16.0, 44.0, 64.0))]
# thumb: from inside the ball of the thumb out to the tip, with the radius at each point
THUMB = [((14.0, -20.0, -7.0), 12.5), ((46.0, -46.0, -15.0), 11.0), ((74.0, -60.0, -23.0), 9.8),
         ((94.0, -64.0, -30.0), 8.5)]


def smin(a, b, k):
    """Union with fillets about k wide where the parts meet (polynomial smooth minimum)."""
    h = np.clip(k - np.abs(a - b), 0.0, None) / k
    return np.minimum(a, b) - h * h * k / 4


def along(p, a, b):
    """Position of the points p along the segment a-b (0..1) and their offset from it."""
    ab = b - a
    t = np.clip((p - a) @ ab / (ab @ ab), 0.0, 1.0)[..., None]
    return t, p - (a + t * ab)


def tube(p, a, b, ra, rb):
    """Rounded tube a-b whose oval section (half width in y, half depth in z) grows from ra to rb."""
    a, b, ra, rb = (np.asarray(v, np.float32) for v in (a, b, ra, rb))
    t, q = along(p, a, b)
    r = ra + t * (rb - ra)
    r0 = r.min(axis=-1)
    return (np.sqrt((q[..., 0] / r0) ** 2 + (q[..., 1] / r[..., 0]) ** 2 + (q[..., 2] / r[..., 1]) ** 2) - 1.0) * r0


def capsule(p, a, b, ra, rb):
    a, b = np.asarray(a, np.float32), np.asarray(b, np.float32)
    t, q = along(p, a, b)
    return np.linalg.norm(q, axis=-1) - (ra + t[..., 0] * (rb - ra))


def field(p, cut):
    """Signed distance (negative inside) of a left hand in its own frame: x from the wrist to the fingers, z toward
    the back of the hand, the thumb at -y."""
    d = smin(tube(p, (-200.0, 0.0, -4.0), (0.0, 0.0, 0.0), (34.0, 27.0), (28.0, 19.0)),
             tube(p, (12.0, -2.0, -1.0), (84.0, 0.0, -3.0), (33.0, 16.0), (41.0, 12.0)), 18.0)
    fingers = np.full(p.shape[:-1], np.inf, np.float32)
    for knuckle, lengths, radii, down in FINGERS:
        a = np.array(knuckle, np.float32)
        for k, (length, deg) in enumerate(zip(lengths, down)):
            b = a + length * np.array([math.cos(math.radians(deg)), 0.0, -math.sin(math.radians(deg))], np.float32)
            fingers = np.minimum(fingers, capsule(p, a, b, radii[k], radii[k + 1]))
            a = b
    d = smin(d, fingers, 7.0)
    thumb = np.full(p.shape[:-1], np.inf, np.float32)
    for (a, ra), (b, rb) in zip(THUMB, THUMB[1:]):
        thumb = np.minimum(thumb, capsule(p, a, b, ra, rb))
    d = smin(d, thumb, 9.0)
    return d if cut is None else np.maximum(d, cut - p[..., 0])


def build(cut=None):
    # nodes half way between whole mm: the cut falls between two of them and comes out flat
    xs = np.arange((FOREARM_TO if cut is None else cut - 6.0) + H / 2, 200.0, H, dtype=np.float32)
    ys = np.arange(-95.0 + H / 2, 70.0, H, dtype=np.float32)
    zs = np.arange(-90.0 + H / 2, 40.0, H, dtype=np.float32)
    f = np.empty((len(xs), len(ys), len(zs)), np.float32)
    Y, Z = np.meshgrid(ys, zs, indexing="ij")
    for i in range(0, len(xs), 25):
        X = xs[i:i + 25, None, None] + 0 * Y[None]
        f[i:i + 25] = field(np.stack([X, np.broadcast_to(Y, X.shape), np.broadcast_to(Z, X.shape)], -1), cut)
    # marching cubes leaves the surface open where the forearm runs out of the grid: the scan's open end
    verts, faces, _, _ = measure.marching_cubes(-f, level=0.0, spacing=(H, H, H))
    m = trimesh.Trimesh(verts + [xs[0], ys[0], zs[0]], faces[:, ::-1], process=True)
    probe = m.triangles_center + 0.5 * m.face_normals
    if np.mean(field(probe.astype(np.float32), cut) > 0) < 0.5:          # normals must point out of the hand
        m.invert()
    return m


def textured(m, chart=20.0):
    """The mesh as a colour scanner exports it: cut into texture charts about `chart` mm wide, with the points on
    their borders stored once per chart, each with the chart's own texture coordinates."""
    piece = np.unique(np.floor(m.triangles_center / chart).astype(np.int64), axis=0, return_inverse=True)[1].ravel()
    key, faces = np.unique(piece[:, None] * len(m.vertices) + m.faces, return_inverse=True)
    n = key // len(m.vertices)
    side = int(np.ceil(np.sqrt(n.max() + 1)))
    uv = (np.c_[n % side, n // side] + 0.5) / side
    return trimesh.Trimesh(m.vertices[key % len(m.vertices)], faces.reshape(-1, 3), process=False,
                           visual=trimesh.visual.TextureVisuals(uv=uv))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("out", nargs="?", default=str(Path(__file__).with_name("demo_hand.stl")))
    ap.add_argument("--side", choices=("left", "right"), default="left")
    ap.add_argument("--cut", nargs="?", const=WRIST_CUT, type=float, metavar="X",
                    help="end in a flat cut: at the wrist, or X mm along the hand")
    ap.add_argument("--unit", choices=("mm", "cm", "m"), default="mm")
    ap.add_argument("--texture", action="store_true", help="as a colour scan: texture charts with seams")
    a = ap.parse_args()
    m = build(a.cut)
    if a.side == "right":
        m.vertices[:, 1] *= -1
        m.invert()
    # scanner coordinates: the hand turned and moved, in the unit asked for
    R = trimesh.transformations.euler_matrix(math.radians(-78.0), math.radians(23.0), math.radians(35.0))
    m.apply_transform(R)
    m.apply_translation([41.0, -12.0, 296.0])
    m.apply_scale({"mm": 1.0, "cm": 0.1, "m": 0.001}[a.unit])
    if a.texture:
        m = textured(m, 20.0 * {"mm": 1.0, "cm": 0.1, "m": 0.001}[a.unit])
    m.export(a.out)
    cut = "" if a.cut is None else f", cut flat at x {a.cut:g}"
    print(f"wrote {a.out}: {a.side} hand{cut}, {len(m.faces)} triangles, "
          f"in {a.unit}")


if __name__ == "__main__":
    main()

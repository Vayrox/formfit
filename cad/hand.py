"""Read a hand scan into the hand frame and turn it into two heightfields.

lower(x, y): lowest skin point above the cell, the surface the hand rests on (palm, curled fingers)
upper(x, y): highest skin point, the back of the hand and the knuckles
Both are NaN where the hand does not cover the cell. The forearm beyond the scan is filled in by
continuing the wrist section (params FOREARM_*), unless the scan has the forearm (P.REAL_FOREARM).
A right hand (P.MIRROR) is mirrored into a left one here.
"""
import gc
import json

import numpy as np
import trimesh
from scipy import ndimage
from scipy.spatial import ConvexHull

import params as P


def load_hand(path=P.SCAN):
    """Largest connected body of the scan in mm (scanners leave small debris)."""
    m = trimesh.load(path, force="mesh")
    # the bare mesh, one vertex per point: a textured scan stores the points on its texture seams once per side (an
    # OBJ with a normal per face corner once per face), so its pieces would come apart below; and a PLY keeps its
    # raw file data with the mesh, which split() would copy into every piece of debris
    m = trimesh.Trimesh(m.vertices, m.faces)
    m.apply_scale(P.SCAN_SCALE)
    return largest_body(m)


def largest_body(m):
    """The body with the most faces; the other pieces are freed at once. A trimesh mesh and its visuals point at
    each other, so Python frees a mesh only in a collection: with a scan of millions of triangles, the copies left
    over would hold gigabytes while the process goes on."""
    parts = m.split(only_watertight=False)
    body = max(parts, key=lambda p: len(p.faces))
    del parts
    gc.collect()
    return body


def _open_edges(m):
    """Edges whose reverse no face has, in the direction their faces run."""
    e = m.faces[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2).astype(np.int64)
    n = len(m.vertices)
    return e[~np.isin(e[:, 0] * n + e[:, 1], e[:, 1] * n + e[:, 0])]


def boundary_loops(m):
    """The scan's holes as closed vertex walks (a pinched vertex, where two hole edges meet, may appear twice)."""
    out = {}
    for a, b in _open_edges(m).tolist():
        out.setdefault(a, []).append(b)

    def step(v):
        w = out[v].pop()
        if not out[v]:
            del out[v]
        return w

    loops = []
    while out:
        a = next(iter(out))
        loop, v = [a], step(a)
        while v != a and v in out:
            loop.append(v)
            v = step(v)
        if v == a and len(loop) > 2:
            loops.append(np.array(loop))
    return loops


def patch_holes(m, max_perimeter=P.HOLE_PATCH):
    """Close small holes with a fan from each hole's centre. A phone scan misses spots the camera can't see
    (hand 2's: three on the thumb ball, above the rim); left open, the palm-side field would drop through to the
    skin on the far side of the hand."""
    V = m.vertices
    new_v, new_f = [], []
    for loop in boundary_loops(m):
        p = V[loop]
        if np.linalg.norm(p - np.roll(p, -1, axis=0), axis=1).sum() > max_perimeter:
            continue
        k = len(V) + len(new_v)
        new_v.append(p.mean(0))
        new_f.append(np.c_[np.roll(loop, -1), loop, np.full(len(loop), k)])
    if not new_v:
        return m
    return trimesh.Trimesh(np.vstack([V, new_v]), np.vstack([m.faces] + new_f), process=True)


def _plane_basis(n):
    e1 = np.cross(n, [0.0, 0.0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0.0, 0.0])
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(n, e1)


def _section_hull(mesh, o, n):
    """Tape-measure outline of the section through o normal to n: (perimeter, centroid in 3D, closed loops)."""
    s = mesh.section(plane_origin=o, plane_normal=n)
    if s is None:
        return None
    pts = np.vstack([s.vertices[e.points] for e in s.entities])
    e1, e2 = _plane_basis(n)
    q = np.c_[(pts - o) @ e1, (pts - o) @ e2]
    h = q[ConvexHull(q).vertices]
    a, b = h, np.roll(h, -1, axis=0)
    cr = a[:, 0] * b[:, 1] - b[:, 0] * a[:, 1]
    c2 = np.array([((a[:, 0] + b[:, 0]) * cr).sum(), ((a[:, 1] + b[:, 1]) * cr).sum()]) / (3 * cr.sum())
    loops = [s.vertices[e.points] for e in s.entities if e.closed]
    big = [l for l in loops if np.linalg.norm(np.diff(l, axis=0), axis=1).sum() > 40.0]
    return np.linalg.norm(a - b, axis=1).sum(), o + c2[0] * e1 + c2[1] * e2, len(big)


def arm_frame(hand, dorsal, proximal=None):
    """Frame for a scan with the forearm on it (no flat wrist cut): x along the forearm axis through the
    sections' centres, origin in the wrist = the narrowest section between forearm and thumb, z toward
    `dorsal` (scan coordinates). `proximal` is a point at the forearm's end (default: the centre of the open
    edges, where a scan that was not closed stops). Returns origin, R (rows = x, y, z axes) and the wrist's tape
    measure."""
    V = hand.vertices
    c = V.mean(0)
    a = np.linalg.svd(V - c, full_matrices=False)[2][0]
    p = V[np.unique(_open_edges(hand))].mean(0) if proximal is None else np.asarray(proximal, float)
    if (p - c) @ a > 0:                         # the forearm's end lies behind the wrist
        a = -a
    t = (V - c) @ a
    prof = [(s, *_section_hull(hand, c + a * s, a)) for s in np.arange(t.min() + 10, t.max() - 10, 4.0)]
    split = next(s for s, _, _, n in prof if n >= 2)                # the thumb leaves the palm
    win = [(per, s) for s, per, _, _ in prof if max(t.min() + 15, split - 120) <= s <= split - 30]
    s_w = min(win)[1]
    pts = np.array([_section_hull(hand, c + a * s, a)[1] for s in np.arange(max(t.min() + 10, s_w - 100), s_w - 7, 4.0)])
    x = np.linalg.svd(pts - pts.mean(0), full_matrices=False)[2][0]
    x = x if x @ a > 0 else -x
    o0 = pts.mean(0) + x * ((c + a * s_w - pts.mean(0)) @ x)
    # (sections past the end of a scan cut at the wrist are empty)
    tape, origin = min((h[0], h[1].tolist()) for h in (_section_hull(hand, o0 + x * d, x) for d in np.arange(-20, 20.5, 1.0))
                       if h is not None)
    z = np.asarray(dorsal, float) - x * np.dot(dorsal, x)
    z /= np.linalg.norm(z)
    return np.array(origin), np.vstack([x, np.cross(z, x), z]), tape


def wrist_frame(hand, dorsal, tol_deg=2.0, tol_mm=0.6):
    """Frame from the flat wrist cut: the cap faces share one normal and lie in one plane. z toward `dorsal`
    (scan coordinates).

    Returns origin (cap centroid), R (rows = x, y, z axes in scan coordinates) and the cap's area."""
    fa = hand.facets_area
    seed = hand.facets[int(np.argmax(fa))]
    n = hand.face_normals[seed].mean(0)
    n /= np.linalg.norm(n)
    p0 = hand.triangles_center[seed].mean(0)
    cosang = hand.face_normals @ n
    dist = np.abs((hand.triangles_center - p0) @ n)
    cap = (cosang > np.cos(np.radians(tol_deg))) & (dist < tol_mm)
    tri = hand.triangles[cap]
    area = hand.area_faces[cap]
    origin = (tri.mean(1) * area[:, None]).sum(0) / area.sum()
    x = -n                                       # into the hand
    z0 = np.asarray(dorsal, float)
    z = z0 - x * np.dot(z0, x)
    z /= np.linalg.norm(z)
    y = np.cross(z, x)
    return origin, np.vstack([x, y, z]), area.sum()


def to_frame(pts, origin, R):
    return (pts - origin) @ R.T


def grid_axes():
    xs = np.arange(P.X_RANGE[0], P.X_RANGE[1] + 1e-9, P.GRID)
    ys = np.arange(P.Y_RANGE[0], P.Y_RANGE[1] + 1e-9, P.GRID)
    return xs, ys


def surface_samples(hand, origin, R, spacing=0.25):
    """Dense points on the skin in the hand frame: vertices plus a barycentric lattice on larger triangles.
    (Random points left some 0.5 mm cells empty on a 2 mm phone scan; such a cell took its height from the far
    side of the hand.)"""
    pts = [hand.vertices]
    tri = hand.triangles
    n = np.ceil(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2).max(1) / spacing).astype(int)
    for k in np.unique(n[n >= 2]):
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing="ij")
        u, v = (i[i + j <= k] / k)[None, :, None], (j[i + j <= k] / k)[None, :, None]
        t = tri[n == k][:, None]
        pts.append((t[..., 0, :] + u * (t[..., 1, :] - t[..., 0, :]) + v * (t[..., 2, :] - t[..., 0, :])).reshape(-1, 3))
    return to_frame(np.vstack(pts), origin, R)


def heightfields(Pf, x_min=0.15):
    """lower / upper skin height per grid cell (NaN = no hand). Points with x < x_min are ignored: with a
    wrist cut (x < 0.15 lies inside the cap tolerance) the forearm is synthesised separately."""
    xs, ys = grid_axes()
    ix = np.round((Pf[:, 0] - xs[0]) / P.GRID).astype(int)
    iy = np.round((Pf[:, 1] - ys[0]) / P.GRID).astype(int)
    ok = (ix >= 0) & (ix < len(xs)) & (iy >= 0) & (iy < len(ys)) & (Pf[:, 0] > x_min)
    ix, iy, z = ix[ok], iy[ok], Pf[ok, 2]
    lo = np.full((len(xs), len(ys)), np.inf)
    hi = np.full((len(xs), len(ys)), -np.inf)
    np.minimum.at(lo, (ix, iy), z)
    np.maximum.at(hi, (ix, iy), z)
    cover = np.isfinite(lo)
    # close pinholes in the coverage (sparse sampling along steep sides) without growing the outline
    filled = ndimage.binary_closing(cover, iterations=2) & ndimage.binary_fill_holes(cover)
    lo[~cover] = np.nan
    hi[~cover] = np.nan
    lo = _inpaint(lo, filled & ~cover, np.nanmin)
    hi = _inpaint(hi, filled & ~cover, np.nanmax)
    return lo, hi


def _inpaint(H, holes, pick):
    """Fill hole cells from their 3x3 neighbourhood, repeatedly."""
    H = H.copy()
    for _ in range(6):
        todo = holes & np.isnan(H)
        if not todo.any():
            break
        for i, j in np.argwhere(todo):
            nb = H[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2]
            if np.isfinite(nb).any():
                H[i, j] = pick(nb)
    return H


def wrist_section(hand, origin, R, x=0.6):
    """Closed outline of the hand frame section at x (y, z columns)."""
    loc = hand.copy()
    loc.vertices = to_frame(hand.vertices, origin, R)
    sec = loc.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
    loops = [sec.vertices[e.points][:, 1:] for e in sec.entities]
    return max(loops, key=len)


def outline_centre(ring):
    """Centre of a closed outline, weighted by its length: a section has a point wherever it cuts a mesh edge, so
    the mean of its points moves toward where the mesh is finer (a palm scanned twice over), this one does not."""
    b = np.roll(ring, -1, axis=0)
    seg = np.linalg.norm(b - ring, axis=1)
    return ((ring + b) / 2 * seg[:, None]).sum(0) / seg.sum()


def forearm_fields(section, lo, hi):
    """Continue the wrist section up the forearm: at x < 0 the outline is the wrist outline scaled about its
    centroid by 1 + FOREARM_GROWTH * t across and over the back, by 1 + FOREARM_DROP * t below the centroid
    (t = -x / FOREARM_LEN, at most 1). Fills lo/hi in place for x <= 0."""
    xs, ys = grid_axes()
    c = outline_centre(section)
    rel = section - c
    palm = rel[:, 1] < 0
    for i, x in enumerate(xs):
        if x > 0.15:
            break
        t = min(-x, P.FOREARM_LEN) / P.FOREARM_LEN
        s = 1.0 + P.FOREARM_GROWTH * t
        ring = c + rel * np.c_[np.full(len(rel), s), np.where(palm, 1.0 + P.FOREARM_DROP * t, s)]
        for j, y in enumerate(ys):
            zz = _ring_z_at(ring, y)
            if zz is not None:
                lo[i, j], hi[i, j] = zz
    return lo, hi


def _ring_z_at(ring, y):
    """Lowest and highest z where the closed outline crosses the line at y."""
    a, b = ring, np.roll(ring, -1, axis=0)
    t = (y - a[:, 0]) / np.where(b[:, 0] != a[:, 0], b[:, 0] - a[:, 0], np.nan)
    hit = (t >= 0) & (t < 1)
    if not hit.any():
        return None
    z = a[hit, 1] + t[hit] * (b[hit, 1] - a[hit, 1])
    return z.min(), z.max()


def field_key(path):
    """The profile values the heightfields depend on. formfit.py rewrites the profile with the joint height and the
    thumb rest after stage 2; neither enters the fields, so the cache stays good (a dense scan takes minutes)."""
    return json.dumps([str(path), P.SCAN_SCALE, P.PATCH_HOLES, P.FRAME, list(P.SCAN_DORSAL), P.PROFILE.get("proximal"),
                       P.MIRROR, P.REAL_FOREARM, list(P.X_RANGE), list(P.Y_RANGE), P.FOREARM_GROWTH, P.FOREARM_DROP])


def build(path=P.SCAN, cache=True):
    """Hand frame + heightfields (cached in work/ for the scan, code and profile values they came from)."""
    P.WORK.mkdir(parents=True, exist_ok=True)
    f = P.WORK / "fields.npz"
    sources = [path, P.ROOT / "cad" / "params.py", P.ROOT / "cad" / "hand.py"]
    key = field_key(path)
    if cache and f.exists() and f.stat().st_mtime > max(p.stat().st_mtime for p in sources):
        d = np.load(f)
        if "key" in d.files and str(d["key"]) == key:
            return {k: d[k] for k in d.files if k != "key"}
    hand = load_hand(path)
    if P.PATCH_HOLES:
        hand = patch_holes(hand)
        gc.collect()
    if P.FRAME == "arm":
        # cap_area holds the wrist's tape here; a scan closed by a flat cut on the forearm has no open edges to
        # tell its end, so its profile names the end
        origin, R, cap_area = arm_frame(hand, P.SCAN_DORSAL, P.PROFILE.get("proximal"))
        sec = wrist_section(hand, origin, R, x=0.0)
    else:
        origin, R, cap_area = wrist_frame(hand, P.SCAN_DORSAL)
        sec = wrist_section(hand, origin, R)
    Pf = surface_samples(hand, origin, R)
    if P.MIRROR:
        Pf[:, 1] *= -1
        sec[:, 0] *= -1
    lo, hi = heightfields(Pf, x_min=-np.inf if P.REAL_FOREARM else 0.15)
    if not P.REAL_FOREARM:
        lo, hi = forearm_fields(sec, lo, hi)
    out = dict(origin=origin, R=R, lower=lo, upper=hi, section=sec, cap_area=np.array(cap_area))
    np.savez_compressed(f, key=np.array(key), **out)
    return out


if __name__ == "__main__":
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    d = build(cache=False)
    xs, ys = grid_axes()
    sec = d["section"]
    per = np.linalg.norm(np.diff(np.vstack([sec, sec[:1]]), axis=0), axis=1).sum()
    print(f"{'wrist tape' if P.REAL_FOREARM else 'cap area'} {float(d['cap_area']):.0f}; wrist section "
          f"{np.ptp(sec[:,0]):.1f} x {np.ptp(sec[:,1]):.1f} mm, perimeter {per:.0f} mm")
    lo, hi = d["lower"], d["upper"]
    fig, axs = plt.subplots(1, 3, figsize=(18, 6))
    ext = [ys[0], ys[-1], xs[0], xs[-1]]
    for ax, H, t in ((axs[0], lo, "lower (palm side)"), (axs[1], hi, "upper (back of hand)"), (axs[2], hi - lo, "thickness")):
        im = ax.imshow(H, origin="lower", extent=ext, cmap="viridis")
        ax.set_title(t); ax.set_xlabel("y (thumb at -y)"); ax.set_ylabel("x (wrist 0 -> fingers)")
        fig.colorbar(im, ax=ax, shrink=0.8)
    fig.tight_layout()
    (P.ROOT / "renders" / f"scan{P.TAG}").mkdir(parents=True, exist_ok=True)
    fig.savefig(P.ROOT / "renders" / f"scan{P.TAG}" / "heightfields.png", dpi=80)
    print("cells covered:", int(np.isfinite(lo).sum()))

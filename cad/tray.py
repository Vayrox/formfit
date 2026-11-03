"""The cradle the hand rests in: PETG shell + TPU liner, both from the palm-side heightfield.

The surfaces are normal offsets of the smoothed lower skin envelope, so the liner touches the hand
everywhere at the same distance. The walls stop below the hand's widest line, so the hand goes in from
above and nothing hooks over it. Under the distal forearm the shell grows a flat pad with the seat for
the cradle's rosette ring and a printed M16 thread; strap tabs sit on both rims.
"""
import math

import manifold3d as mf
import numpy as np
from scipy import ndimage

import fields as F
import hand as Hd
import meshlib as M
import mount
import params as P
from sdf import smin


def equator_rims(lo, hi, xs, ys):
    """Rim height per cell: a little below the hand's widest line, lower on the thumb side."""
    cover = np.isfinite(lo)
    n = len(xs)
    rad = np.full(n, np.nan)        # rim height on the -y (thumb) side, per x row
    uln = np.full(n, np.nan)
    yc = np.full(n, np.nan)
    for i in range(n):
        js = np.flatnonzero(cover[i])
        if len(js) < 3:
            continue
        j0, j1 = js[0], js[-1]
        # nanmean: a finger edge can be a sliver narrower than 3 cells. One NaN here once spread through the
        # smoothing below and cut hand 2's shell off across all four fingers (x 120-168)
        rad[i] = 0.5 * (np.nanmean(lo[i, j0:j0 + 3]) + np.nanmean(hi[i, j0:j0 + 3]))
        uln[i] = 0.5 * (np.nanmean(lo[i, j1 - 2:j1 + 1]) + np.nanmean(hi[i, j1 - 2:j1 + 1]))
        yc[i] = 0.5 * (ys[j0] + ys[j1])
    idx = np.arange(n)
    for a in (rad, uln, yc):
        ok = np.isfinite(a)
        a[~ok] = np.interp(idx[~ok], idx[ok], a[ok])
        a[:] = ndimage.gaussian_filter1d(a, 6.0 / P.GRID, mode="nearest")
    rad -= P.RIM_BELOW_EQUATOR_THUMB
    uln -= P.RIM_BELOW_EQUATOR
    # blend across the hand around its centre line (10 mm wide)
    t = np.clip((ys[None, :] - yc[:, None]) / 10.0 + 0.5, 0, 1)
    t = t * t * (3 - 2 * t)
    rim = rad[:, None] * (1 - t) + uln[:, None] * t
    if P.THUMB_REST is not None:
        # under a thumb that stands off the palm the walls rise to the fingers' height (eased in over 10 mm)
        x0, _, y_web = P.THUMB_REST
        a = np.clip((xs - x0) / 10.0, 0, 1)
        rim = rim + ((a * a * (3 - 2 * a))[:, None] * (ys < y_web)[None, :]
                     * (P.RIM_BELOW_EQUATOR_THUMB - P.RIM_BELOW_EQUATOR))
    return rim


def end_taper(rim, skin, xs):
    """Toward the proximal end the walls run out on a quarter circle instead of stopping square."""
    x_end = -P.FOREARM_LEN
    t = np.clip((x_end + P.END_TAPER - xs) / P.END_TAPER, 0, 1)
    k = 1 - np.sqrt(1 - t ** 2)
    floor = np.nanmin(np.where(skin < F.BIG / 2, skin, np.nan), axis=1, initial=F.BIG)
    floor = np.where(np.isfinite(floor), floor, 0.0)
    drop = np.clip(rim - (floor[:, None] + 3.0), 0, None)
    return rim - k[:, None] * drop


def pad_field(xs, ys):
    """Underside of the rosette pad: flat at the ring's root plane out to PAD_R, then a flare up into
    the shell (PAD_SLOPE >= 1: prints without support when the tray stands on the pad)."""
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    d = np.hypot(X - P.PIVOT[0], Y - P.PIVOT[1])
    return P.Z_ROSETTE + P.ROSETTE_H / 2 + P.PAD_SLOPE * np.clip(d - P.PAD_R, 0, None)


def finger_lanes(s):
    """Cells the cradle may keep, and whether that cuts the hand short. In each lane along the hand it stops at the
    first finger cell that would reach below the pad face, and at X_END. The walls beside a cut finger go with it
    (else they stood on past its edge as horns)."""
    xs = s["xs"]
    z_pad = P.Z_ROSETTE + P.ROSETTE_H / 2
    fingers = (xs >= P.FUNNEL_FROM_X)[:, None]
    deep = s["shell_in"] & fingers & (s["shell_bot"] < z_pad - 0.01)
    cut = np.maximum.accumulate(deep, axis=0)               # everything distal of a too-deep cell in its lane
    w = int(round(8.0 / P.GRID))
    cut = cut | (ndimage.binary_dilation(cut, np.ones((1, 2 * w + 1), bool)) & ~s["hand"])
    if P.X_END is not None:
        cut = cut | (xs > P.X_END)[:, None]
    if P.THUMB_REST is not None:
        _, x1, y_web = P.THUMB_REST
        cut = cut | ((xs > x1)[:, None] & (s["ys"] < y_web)[None, :])
    return (xs >= -P.FOREARM_LEN)[:, None] & ~cut, bool((cut & s["shell_in"]).any())


def opening(mask, r):
    """Plan opening with a disk of radius r: parts narrower than 2 r go, convex corners round off to r.
    Edge-padded, so the grid's border makes no corners of its own."""
    k = int(round(r / P.GRID))
    disk = np.hypot(*np.mgrid[-k:k + 1, -k:k + 1]) <= k
    return ndimage.binary_opening(np.pad(mask, k, mode="edge"), disk)[k:-k, k:-k]


def largest(mask):
    lab, n = ndimage.label(mask)
    if n < 2:
        return mask
    return lab == 1 + np.argmax(ndimage.sum(mask, lab, range(1, n + 1)))


def signed_distance(mask, sigma):
    """Distance to the edge of a cell mask in mm, > 0 inside (the edge runs half a cell outside the last cell),
    smoothed by a gaussian of sigma mm: the grid's stair steps go, a straight edge stays where it is."""
    d = np.where(mask, ndimage.distance_transform_edt(mask) - 0.5, 0.5 - ndimage.distance_transform_edt(~mask))
    return ndimage.gaussian_filter(d * P.GRID, sigma / P.GRID, mode="nearest")


def front_arc(K, A, xs, ys):
    """Cells behind one arc of FRONT_R across the fingers: the largest such arc that stays inside the walls (A) in
    every lane, so no lane's limit or gap between fingers leaves a notch. Only the lanes that reach within 25 mm of
    the front count: where the side walls turn into the front, the outline's own rounding takes over."""
    has = K.any(axis=0)
    last_k = xs[K.shape[0] - 1 - np.argmax(K[::-1], axis=0)]
    cols = has & (last_k >= last_k[has].max() - 25.0)
    f = xs[A.shape[0] - 1 - np.argmax(A[::-1], axis=0)][cols] + P.GRID / 2
    y = ys[cols]
    yc = y.mean()
    bow = (y - yc) ** 2 / (2 * P.FRONT_R)
    best = max((np.sum(np.min(f - m * (y - yc) + bow) + m * (y - yc) - bow), m) for m in np.linspace(-1, 1, 201))
    m = best[1]
    x0 = np.min(f - m * (y - yc) + bow)
    Y = ys[None, :] - yc
    return xs[:, None] + P.GRID / 2 <= x0 + m * Y - Y ** 2 / (2 * P.FRONT_R)


def outline_mask(s, lanes, cut):
    """The cradle's plan as a cell mask: the walls' own extent, opened by OUTLINE_R (hand 2's thumb channel and thin
    wall ends go), one piece; a cut front runs on an arc and its corners are opened again."""
    A = s["shell_in"] & lanes
    K = largest(opening(A, P.OUTLINE_R))
    if cut:
        K = largest(opening(K & front_arc(K, A, s["xs"], s["ys"]), P.OUTLINE_R))
    return K


def bead(d):
    """Height of the liner cap over the rim at d mm inside the outline: rounded off toward the edge."""
    t = np.clip(d / P.BEAD_T, 0, 1)
    return P.BEAD_T * np.sqrt(1 - (1 - t) ** 2)


def closing(mask, r):
    k = int(round(r / P.GRID))
    disk = np.hypot(*np.mgrid[-k:k + 1, -k:k + 1]) <= k
    return ndimage.binary_closing(np.pad(mask, k, mode="edge"), disk)[k:-k, k:-k]


def strap_tabs(s, C, K):
    """Strap tabs as lobes of the outline: a wing over the strap's width plus 6 mm each side stands TAB_REACH out
    from the wall and rises outward at TAB_TILT from the rim (prints without support; the strap leaves its slot
    already heading over the arm). Returns the plan with the wings (corners and roots rounded by TAB_ROUND, slots
    cut), the zone where the wing surfaces apply, and the wings' top and bottom there. The bottom runs on into the
    wall under the rim, so the wing's underside meets the wall in a fillet, not in a step."""
    xs, ys, rim = s["xs"], s["ys"], s["rim"]
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    gx, gy = np.gradient(C, P.GRID)
    out = -C                                                    # mm outside the wall's outline
    cos = math.cos(math.radians(P.TAB_TILT))
    w_slot = P.SLOT_W / cos                                     # the vertical cut opens SLOT_W across the wing
    half = P.STRAP_W / 2 + 6
    e = P.OUTLINE_INSET                                         # the mask is drawn this much bigger (see build)
    lobes = np.zeros(C.shape, bool)
    slots = np.zeros(C.shape, bool)
    zone = np.zeros(C.shape, bool)
    fade = np.full(C.shape, F.BIG)
    for xcs in P.STRAPS.values():
        for x_c, side in zip(xcs, (1, -1)):                    # side +1 = ulnar (+y), -1 = thumb side
            i = int(round((x_c - xs[0]) / P.GRID))
            js = np.flatnonzero(C[i] > 0)
            j = js[-1] if side > 0 else js[0]
            p = (xs[i], ys[j] + side * P.GRID * C[i, j] / (C[i, j] - C[i, j + side]))
            n = -np.array([gx[i, j], gy[i, j]])
            n /= np.linalg.norm(n)
            u = -(X - p[0]) * n[1] + (Y - p[1]) * n[0]        # along the wall
            v = (X - p[0]) * n[0] + (Y - p[1]) * n[1]          # outward
            near = (v > -12.0) & (v < P.TAB_REACH + 8.0) & (np.abs(u) < half + 12.0)
            zone |= near
            lobes |= near & (np.abs(u) <= half + e) & (out <= P.TAB_REACH + e)
            q = np.hypot(np.clip(np.abs(u) - (P.STRAP_W + 2.0 - w_slot) / 2, 0, None), out - P.SLOT_FROM - w_slot / 2)
            slots |= near & (q <= w_slot / 2 - e)
            # past the wing's straight part the fillet under it runs out
            fade = np.where(near, np.minimum(fade, 0.5 * np.clip(np.abs(u) - (half - P.TAB_ROUND), 0, None) ** 2), fade)
    plan = opening(K | lobes, P.TAB_ROUND + e)
    k = int(round((P.TAB_ROUND + 1.0) / P.GRID))
    roots = closing(plan, P.TAB_ROUND - e) & ndimage.binary_dilation(lobes & ~K, np.hypot(*np.mgrid[-k:k + 1, -k:k + 1]) <= k)
    tan = math.tan(math.radians(P.TAB_TILT))
    top = rim + tan * out
    # under the wall the wing's underside turns and climbs back inward just as steeply: a rounded keel under the
    # rim, which the fillet joins to the wall's outside (a flat wall would otherwise get a deep fin)
    bot = rim - P.TAB_T / cos + tan * np.sqrt(C * C + 1.5 ** 2) + fade * np.clip(C / 2.0, 0, 1) ** 2
    return (plan | roots) & ~slots, zone, top, bot


def edge_tpu(d, full):
    """Liner thickness d mm inside an edge where the outline cuts through the liner: EDGE_TPU at the edge, rounding
    up to its full thickness over END_ROUND, so the fingers hang over a soft edge."""
    t = np.clip(d / P.END_ROUND, 0, 1)
    return P.EDGE_TPU + (full - P.EDGE_TPU) * np.sqrt(1 - (1 - t) ** 2)


def surfaces():
    """Rim and the offset surfaces of skin, liner and shell on the grid, before the outline is drawn."""
    d = Hd.build()
    xs, ys = Hd.grid_axes()
    lo = d["lower"].copy()
    hi = d["upper"].copy()
    rim = equator_rims(lo, hi, xs, ys)
    # see-through gaps inside the outline (between thumb and index): floor them at the lowest skin
    # around the gap, so no liner pillar stands up between the fingers
    cover = np.isfinite(lo)
    holes, n = ndimage.label(ndimage.binary_fill_holes(cover) & ~cover)
    for k in range(1, n + 1):
        h = holes == k
        rim_cells = ndimage.binary_dilation(h, iterations=2) & cover
        lo[h] = np.nanmin(lo[rim_cells])
    # trim walls near the outline only: inside the hand the rim climbs away (2 mm per mm)
    inside = ndimage.distance_transform_edt(np.isfinite(lo)) * P.GRID
    rim = rim + 2.0 * np.clip(inside - P.RIM_ZONE, 0, None)
    L = np.where(np.isfinite(lo), lo, F.BIG)
    L = F.smooth_from_below(L, 4.0)
    # finger region: pockets become funnels (inside the hand outline only, the outer walls stay)
    w = np.clip((xs - P.FUNNEL_FROM_X) / 15.0, 0, 1)[:, None]
    w = w * w * (3 - 2 * w)
    Lf = F.funnel(np.where(L < F.BIG / 2, L, 1e4), P.FUNNEL_SLOPE, 30.0)
    L = np.where(np.isfinite(lo), np.minimum(L, w * Lf + (1 - w) * L), F.BIG)
    # round the funnel rims (only ever lowers the surface, so it can't press into the hand)
    L = np.where(np.isfinite(lo), F.smooth_from_below(L, P.FUNNEL_ROUND), F.BIG)
    # one smooth line from the forearm over the wrist into the palm heel
    v = np.clip((20.0 - xs) / 15.0, 0, 1)[:, None]
    v = v * v * (3 - 2 * v)
    L = np.where(np.isfinite(lo), np.minimum(L, v * F.smooth_from_below_x(L, P.WRIST_ROUND) + (1 - v) * L), F.BIG)
    # more room on the forearm (muscle moves under the cuff), eased in over 15 mm behind the wrist
    e = np.clip(-xs / 15.0, 0, 1)
    extra = (e * e * (3 - 2 * e))[:, None] * P.FOREARM_EXTRA_CLEAR
    skin = F.below(L, P.CLEAR) - extra
    liner_bot = F.below(L, P.CLEAR + P.LINER_T) - extra
    shell_bot = F.below(L, P.CLEAR + P.LINER_T + P.SHELL_T) - extra
    # one calm outer form: fill the dips between finger bumps from below (never thinner than SHELL_T)
    shell_bot = F.smooth_from_below(shell_bot, P.OUTER_SMOOTH)
    skin, liner_bot, shell_bot = (F.soften(H, P.SOFTEN) for H in (skin, liner_bot, shell_bot))
    rim = end_taper(rim, skin, xs)
    shell_top = np.minimum(liner_bot, rim)
    shell_in = (shell_bot < shell_top - 0.05) & (shell_bot < F.BIG / 2)
    return dict(xs=xs, ys=ys, hand=np.isfinite(lo), rim=rim, skin=skin, liner_bot=liner_bot,
                shell_bot=shell_bot, shell_top=shell_top, shell_in=shell_in)


def build(s=None, tabs=True):
    """Shell and liner as slabs B <= z <= T over the grid, each cut in plan where its outline field C (mm, > 0
    inside) runs out: the liner's ends with the walls, the shell's adds the strap wings."""
    s = s or surfaces()
    xs, ys, rim, skin, liner_bot = s["xs"], s["ys"], s["rim"], s["skin"], s["liner_bot"]
    shell_bot, shell_top, shell_in = s["shell_bot"], s["shell_top"], s["shell_in"]
    z_pad = P.Z_ROSETTE + P.ROSETTE_H / 2
    stem = None
    if P.PAD_SLOPE <= 2.0:
        # a flare the grid follows: part of the shell's underside
        shell_bot = np.where(shell_in, np.minimum(shell_bot, pad_field(xs, ys)), shell_bot)
    else:
        # a steep stem is its own slab, cut round: on the grid its side came out ribbed. Its top reaches 1 mm into
        # the shell
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        stem = (np.full(shell_bot.shape, z_pad), np.where(shell_in, shell_bot + 1.0, np.nan),
                P.PAD_R - np.hypot(X - P.PIVOT[0], Y - P.PIVOT[1]))
    lanes, cut = finger_lanes(s)
    K = outline_mask(s, lanes, cut)
    C = signed_distance(K, P.OUTLINE_SMOOTH) - P.OUTLINE_INSET
    # liner: sits on the shell everywhere and caps the rim; where the outline cuts through it, its edge rounds off.
    # (Switching to its own offset outside the walls' cells notched its edge wherever the outline ran past them)
    liner_b = shell_top
    skin_t = np.where(skin < F.BIG / 2, skin, F.BIG)
    liner_t = np.minimum(skin_t, rim + bead(C))
    # round the edge where the wall meets the bead (a ball rolled under it only takes TPU away, never toward the
    # hand): on the grid a near-upright wall met the flat bead in a staircase
    liner_t = np.where(C > P.BEAD_T, F.smooth_from_below(liner_t, P.WALL_EDGE_R), liner_t)
    liner_t = np.minimum(liner_t, liner_b + edge_tpu(C, np.maximum(skin_t - liner_b, P.EDGE_TPU)))
    if tabs:
        plan, zone, w_top, w_bot = strap_tabs(s, C, K)
    else:
        plan, zone, w_top, w_bot = K, np.zeros(K.shape, bool), None, None
    Cs = np.minimum(signed_distance(plan, P.OUTLINE_SMOOTH) - P.OUTLINE_INSET, np.where(zone, F.BIG, C))
    B = np.where(zone, smin(shell_bot, w_bot, 3.0), shell_bot) if tabs else shell_bot
    T = np.where(zone & (C <= 0), w_top, shell_top) if tabs else shell_top
    low = (Cs > 0) & (B < T) & (B < z_pad - 0.01)
    if low.any():
        i, j = np.nonzero(low)
        raise ValueError(f"the shell reaches {z_pad - B[low].min():.1f} mm below its pad face "
                         f"(x {xs[i].min():.0f}..{xs[i].max():.0f}): it could not print standing on it. "
                         "Lower Z_ROSETTE or shorten FOREARM_LEN")
    out = {}
    for name, (B_, T_, C_) in (("shell", (B, T, Cs)), ("liner", (liner_b, liner_t, C))):
        ok = (B_ < F.BIG / 2) & (T_ < F.BIG / 2)
        out[name] = (np.where(ok, B_, np.nan), np.where(ok, T_, np.nan), C_)
    return dict(xs=xs, ys=ys, outline=C, liner_bot=liner_bot, stem=stem, **out)


def at(r, A, x, y):
    i = int(round((x - r["xs"][0]) / P.GRID))
    j = int(round((y - r["ys"][0]) / P.GRID))
    return A[i, j]


# ---------------- solids ----------------
def honeycomb(ok, clear, x0, x1, pitch):
    """The largest regular honeycomb patch between x0 and x1 whose every cell passes ok(x, y): rows across the arm
    one row pitch apart, alternately n and n - 1 cells, all centred on one line, so the patch has a calm outline.
    Of equally large patches the one that keeps most clear of the edge wins (clear(x, y): mm inside the outline)."""
    rows = np.arange(x0, x1 + 1e-9, pitch * math.sqrt(3) / 2)
    best, best_key = [], (0, 0.0)
    for yc in np.arange(-20.0, 20.1, 1.0):
        for n in range(2, 9):
            for first in (n, n - 1):
                good = []
                for k, x in enumerate(rows):
                    m = first if k % 2 == 0 else 2 * n - 1 - first
                    pts = [(x, yc + (q - (m - 1) / 2) * pitch) for q in range(m)]
                    good.append(pts if all(ok(*p) for p in pts) else None)
                # longest run of rows that all pass
                run = []
                for pts in good + [None]:
                    if pts is None:
                        key = (sum(map(len, run)), min((clear(*p) for row in run for p in row), default=0.0))
                        if key > best_key:
                            best, best_key = run, key
                        run = []
                    else:
                        run = run + [pts]
    return [p for row in best for p in row]


def vent_cutters(r):
    """Hex vents through shell and liner: a honeycomb patch on the forearm and one in the palm, each clear of the
    edges (10 mm), the pad and steep parts of the floor."""
    xs, ys = r["xs"], r["ys"]
    B = r["shell"][0]
    inside = r["outline"]
    gx, gy = np.gradient(np.where(np.isfinite(B), B, 0.0), P.GRID)
    slope = np.hypot(gx, gy)
    pitch, keep_out = 10.0, P.PAD_R + 6.0

    def ok(x, y):
        i, j = int(round((x - xs[0]) / P.GRID)), int(round((y - ys[0]) / P.GRID))
        return (0 <= i < len(xs) and 0 <= j < len(ys) and inside[i, j] >= 9.0 and slope[i, j] <= 0.6
                and math.hypot(x - P.PIVOT[0], y - P.PIVOT[1]) >= keep_out)

    def clear(x, y):
        return inside[int(round((x - xs[0]) / P.GRID)), int(round((y - ys[0]) / P.GRID))]

    px = P.PIVOT[0]
    # forearm, then palm (the finger pockets start at FUNNEL_FROM_X)
    pts = (honeycomb(ok, clear, -P.FOREARM_LEN + 9.0, px - keep_out, pitch)
           + honeycomb(ok, clear, px + keep_out, P.FUNNEL_FROM_X - 5.0, pitch))
    cuts = [M.extrude_z(M.circle(3.6, 6, center=p), -100.0, 100.0) for p in pts]
    return M.union(cuts) if cuts else None


def solids(r=None, vents=True, tabs=True):
    r = r or build(tabs=tabs)
    xs, ys = r["xs"], r["ys"]
    out = {}
    for name, edge_r in (("shell", 0.8), ("liner", 0.8)):
        B, T, C = r[name]
        on = (C > 0) & (B < T)
        m = F.slab_mesh(B, T, xs, ys, np.min(B[on]), np.max(T[on]), dz=0.25, cut=C, edge_r=edge_r)
        out[name] = M.from_trimesh(m, keep_largest=True)
    px, py = P.PIVOT
    z_pad = P.Z_ROSETTE + P.ROSETTE_H / 2          # pad face = root plane of the cradle's ring
    shell = out["shell"]
    if r["stem"] is not None:
        B, T, C = r["stem"]
        on = (C > 0) & (B < T)
        shell = shell + M.from_trimesh(F.slab_mesh(B, T, xs, ys, z_pad, np.max(T[on]), cut=C, edge_r=0.8),
                                       keep_largest=True)
    # 12-sided seat for the ring around the hub that carries the M16 thread (corner on +x, like the mount's)
    seat = mount.ring_seat(P.RING_BASE + 1.0).translate((px, py, z_pad + P.RING_BASE))
    shell = shell - seat
    z_top = min(at(r, r["liner_bot"], px, py) - P.FLOOR_ABOVE_THREAD, z_pad + P.THREAD_LEN)
    hole = M.thread_hole(*P.KNOB_THREAD, z_pad - 0.01, z_top, clearance=P.THREAD_CLEAR, sink=(1.0, 0.0))
    liner = out["liner"]
    if vents:
        v = vent_cutters(r)
        if v is not None:
            shell = shell - v
            liner = liner - v
    # "built" stays in the frame the hand was built in (left hand), where the mount sits at P.PIVOT
    built = dict(shell=shell - hole.translate((px, py, 0)), liner=liner)
    final = built
    if P.MIRROR:
        # a right hand was built as a left one: mirror shell and liner back, then cut the thread, so it stays
        # right-handed and takes the same knob
        final = dict(shell=shell.mirror((0, 1, 0)) - hole.translate((px, -py, 0)), liner=liner.mirror((0, 1, 0)))
    return dict(**final, built=built, fields=r, thread_top=z_top, pad_face=z_pad)


def section_test(shell, liner, x0, x1):
    """Shell and liner between x0 and x1 only: shows the TPU print, the liner's fit in the shell and the fit
    on the hand before the whole cradle is printed. Both pieces print standing on a cut face, without support."""
    box = M.box(x0, x1, -200.0, 200.0, -200.0, 200.0)
    return shell ^ box, liner ^ box


def joint_test_disc(shell, thread_top, pad_face):
    """The shell's pad with the ring seat and the M16 thread, cut out as a disc: the mount set (rings,
    knob, clamp) can be tried before a whole cradle is printed. Prints pad face down like the shell, so the
    seat and the thread come out the way they will on the cradle."""
    r = P.PAD_R + 2.0
    z_cut = thread_top + P.FLOOR_ABOVE_THREAD          # inside of the shell at the pivot
    disc = shell ^ M.cyl(r, pad_face - 1.0, z_cut, center=P.PIVOT)
    # the cradle's floor dips up to ~1 mm below z_cut here: fill it, the disc gets one flat top. The fill keeps
    # to the disc's own shadow: on the thumb side the shell's edge cuts into the disc, and a full round fill
    # hung out there as a 1.5 mm lip over nothing (it showed as a slant on the first v2 print, 2026-10-28)
    # The fill stands 0.1 inside the disc's walls: right on them, the faces coincided and left an open flap.
    z_fill = thread_top + 0.5
    shadow = disc.project().offset(-0.1, mf.JoinType.Miter)
    return disc + mf.Manifold.extrude(shadow, z_cut - z_fill).translate((0, 0, z_fill))


if __name__ == "__main__":
    # python tray.py [section x0 x1]: shell + liner to work/, or only the slice between x0 and x1 to work/asm
    import sys
    import time
    t0 = time.time()
    section = sys.argv[1:2] == ["section"]
    s = solids(vents=not section, tabs=not section)        # the test slice leaves out what the look pass redoes
    P.OUT.mkdir(exist_ok=True)
    parts = {"shell": s["shell"], "liner": s["liner"]}
    out = P.WORK
    if section:
        x0, x1 = float(sys.argv[2]), float(sys.argv[3])
        parts = dict(zip(("section_shell", "section_liner"), section_test(s["shell"], s["liner"], x0, x1)))
        out = P.WORK / "asm"
        out.mkdir(parents=True, exist_ok=True)
    for name, m in parts.items():
        M.export(m, out / f"{name}.stl")
        bb = np.round(m.bounding_box(), 1)
        print(f"{name}: {m.num_tri()} tris, volume {m.volume()/1000:.1f} cm3, bbox {bb.tolist()}  ({time.time()-t0:.0f} s)")
    print("thread top", round(s["thread_top"], 2))

"""FormFit generator: the cradle for any hand from its 3D scan, without numbers set by hand.

python formfit.py <scan.stl|obj|ply> --side left|right [--name NAME] [--dir DIR] [--forearm MM] [--wrist MM]
                  [--scale F] [--analyse]

1. Reads the scan (its largest body; mm, cm or m told apart by its size) and finds the forearm's end (an open
   boundary where the scan stops, or a flat cut the scanner closed), the wrist (the narrowest section before the
   thumb leaves the palm), the back of the hand (from the palm's width line and the thumb's side) and how much
   forearm the scan has.
2. Builds the heightfields in a fresh process: does the thumb need a rest (the plan outline leaves it without
   support)? How low must the joint sit so the shell can stand on its pad face, the knob gets its whole thread
   and the hand strap passes over the mount plate? Also how close the relaxed fingers come to the paddle.
3. Saves the profile (DIR/profile.json, default hands/NAME) and runs assemble.py and make_3mf.py (PETG and PLA) on
   it. Every module reads params at import, so each step runs in a process of its own.

--forearm: tape measure round the forearm FOREARM_AT behind the wrist's narrowest point, for a scan that stops at
the wrist: a forearm thicker than the model widens it (FOREARM_GROWTH / DROP); a slimmer one keeps the model's room.
--wrist: caliper width across the wrist at its narrowest point; the scan is scaled so its wrist has that width.
--analyse: print what the scan gives, build nothing.
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import ConvexHull

CAD = Path(__file__).resolve().parent
ROOT = CAD.parent
sys.path.insert(0, str(CAD))

import hand as Hd       # noqa: E402  (pure functions only here: params is the default hand's in this process)
import params as P      # noqa: E402

OPEN_END = 150.0        # an open boundary this long is where the scan stops on the forearm (hand 2's: 910 mm)
CAP_AREA = 400.0        # a flat facet this big across the hand's axis is a cut the scanner closed (evaluator's: 1078)
FOREARM_AT = -60.0      # where --forearm is measured: 60 mm behind the wrist's narrowest point
X_END_MAX = 150.0       # 245 mm from the forearm's end (-FOREARM_LEN): the longest shell that fits the 256 mm bed
ANGLES = range(-45, 46, 15)     # rosette angles the mount is set to (assemble.check tries the same)


# ---------------- stage 1: the scan ----------------
def read_scan(path, scale=None):
    """The scan's largest body in mm, small holes closed. Without `scale` its size tells the unit: a hand with some
    forearm is 120-450 mm long, so a scan under 1 unit long is in metres, one under 60 in centimetres."""
    m = trimesh.load(path, force="mesh")
    if scale is None:
        size = float(m.extents.max())
        scale = 1000.0 if size < 1.0 else 10.0 if size < 60.0 else 1.0
    m.apply_scale(scale)
    return Hd.patch_holes(max(m.split(only_watertight=False), key=lambda p: len(p.faces))), scale


def forearm_end(hand):
    """A point at the forearm's end and what it is: the centre of the scan's long open boundary, or of a big flat
    facet across the hand's axis."""
    V = hand.vertices
    a = np.linalg.svd(V - V.mean(0), full_matrices=False)[2][0]
    loops = [(np.linalg.norm(V[l] - np.roll(V[l], -1, axis=0), axis=1).sum(), l) for l in Hd.boundary_loops(hand)]
    if loops and max(loops, key=lambda t: t[0])[0] >= OPEN_END:
        return V[max(loops, key=lambda t: t[0])[1]].mean(0), "open"
    fa = hand.facets_area
    if len(fa) and fa.max() >= CAP_AREA:
        f = hand.facets[int(np.argmax(fa))]
        if abs(hand.face_normals[f[0]] @ a) > 0.8:
            w = hand.area_faces[f]
            return (hand.triangles_center[f] * w[:, None]).sum(0) / w.sum(), "cap"
    raise ValueError("can't tell the forearm's end: the scan has neither an open end on the forearm nor a flat cut")


def loops_at(loc, x, min_perimeter=40.0):
    """Closed outlines of the section at x through a mesh in the hand frame, biggest first: (perimeter, (y, z))."""
    s = loc.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
    if s is None:
        return []
    out = []
    for e in s.entities:
        p = s.vertices[e.points][:, 1:]
        per = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
        if per >= min_perimeter:
            out.append((per, p))
    return sorted(out, key=lambda t: -t[0])


def thumb_root(loc, x_from=20.0, x_to=160.0):
    """Where the thumb leaves the palm walking from the wrist: the first section with two outlines. Returns x, the
    palm's and the thumb's outline there (the thumb: of several, the one furthest from the palm)."""
    for x in np.arange(x_from, x_to, 2.0):
        ls = loops_at(loc, x)
        if len(ls) >= 2:
            palm = ls[0][1]
            thumb = max((p for _, p in ls[1:]), key=lambda p: np.linalg.norm(p.mean(0) - palm.mean(0)))
            return x, palm, thumb
    raise ValueError("no thumb found: no section between the wrist and the fingertips splits in two")


def palm_line(loc, x0, x1):
    """Direction of the palm's width in the section plane (y, z), averaged over x0..x1: the major axis of each
    section (a doubled-angle mean, since an axis has no sign)."""
    c2 = s2 = 0.0
    for x in np.arange(x0, x1, 2.0):
        ls = loops_at(loc, x)
        if ls:
            p = ls[0][1] - ls[0][1].mean(0)
            u = np.linalg.svd(p, full_matrices=False)[2][0]
            ang = math.atan2(u[1], u[0])
            c2, s2 = c2 + math.cos(2 * ang), s2 + math.sin(2 * ang)
    ang = math.atan2(s2, c2) / 2
    return np.array([math.cos(ang), math.sin(ang)])


def in_frame(hand, origin, R, mirror):
    loc = hand.copy()
    loc.vertices = Hd.to_frame(hand.vertices, origin, R)
    if mirror:
        loc.vertices[:, 1] *= -1
        loc.invert()
    return loc


def hull_perimeter(pts):
    h = pts[ConvexHull(pts).vertices]
    return float(np.linalg.norm(h - np.roll(h, -1, axis=0), axis=1).sum())


def model_tape(section, k, x=FOREARM_AT):
    """Tape measure round the modelled forearm at x (hand.forearm_fields) with FOREARM_GROWTH and DROP times k."""
    rel = section - section.mean(0)
    palm = rel[:, 1] < 0
    t = min(-x, P.FOREARM_LEN) / P.FOREARM_LEN
    s = 1.0 + P.FOREARM_GROWTH * k * t
    return hull_perimeter(rel * np.c_[np.full(len(rel), s), np.where(palm, 1.0 + P.FOREARM_DROP * k * t, s)])


def forearm_scale(section, girth, x=FOREARM_AT):
    """The k for which the modelled forearm's tape at x is `girth` (bisected: the tape grows with k), at least 1."""
    lo, hi = 1.0, 4.0
    if girth <= model_tape(section, lo, x):
        return lo
    if not model_tape(section, lo, x) <= girth <= model_tape(section, hi, x):
        raise ValueError(f"--forearm {girth:.0f} mm is outside what the model reaches from this wrist "
                         f"({model_tape(section, lo, x):.0f}..{model_tape(section, hi, x):.0f} mm)")
    for _ in range(40):
        k = (lo + hi) / 2
        lo, hi = (k, hi) if model_tape(section, k, x) < girth else (lo, k)
    return (lo + hi) / 2


def analyse(scan, side, scale=None, forearm=None):
    """Everything stage 1 can tell from the mesh alone: a profile without thumb rest and joint height yet, plus
    notes for the report."""
    hand, scale = read_scan(scan, scale)
    end, kind = forearm_end(hand)
    mirror = side == "right"
    # a first frame with any back-of-hand direction: x and the origin don't depend on it
    a = np.linalg.svd(hand.vertices - hand.vertices.mean(0), full_matrices=False)[2][0]
    any_z = np.eye(3)[int(np.argmin(np.abs(a)))]
    # a flat cut at the wrist is the frame itself (the evaluator's scan ends there); one further up the forearm is
    # only where the scan stops, and the arm frame finds the wrist as for an open scan
    frame = "arm"
    try:
        origin, R0, _ = Hd.arm_frame(hand, any_z, proximal=end)
        if kind == "cap" and -float(((hand.vertices - origin) @ R0[0]).min()) < P.FOREARM_LEN + 5.0:
            frame = "cut"
    except (ValueError, StopIteration):
        if kind != "cap":
            raise
        frame = "cut"
    if frame == "cut":
        origin, R0, _ = Hd.wrist_frame(hand, any_z)
    loc = in_frame(hand, origin, R0, False)
    x_root, palm, thumb = thumb_root(loc)
    u = palm_line(loc, 15.0, x_root - 5.0)
    s = np.sign((thumb.mean(0) - palm.mean(0)) @ u)
    # a left hand has its thumb at -y, a right one (built mirrored) at +y; z = x cross y
    y = s * u if mirror else -s * u
    z = np.array([-y[1], y[0]])
    dorsal = R0[1] * z[0] + R0[2] * z[1]
    origin, R, _ = (Hd.wrist_frame(hand, dorsal) if frame == "cut" else Hd.arm_frame(hand, dorsal, proximal=end))
    loc = in_frame(hand, origin, R, mirror)
    V = loc.vertices
    behind = -float(V[:, 0].min())                      # forearm on the scan behind the wrist
    real_forearm = frame == "arm" and behind >= P.FOREARM_LEN + 5.0
    sec = Hd.wrist_section(hand, origin, R, x=0.0 if frame == "arm" else 0.6)
    if mirror:
        sec = sec * [-1, 1]
    wrist_tape = hull_perimeter(sec)
    notes = dict(unit_scale=scale, forearm_end=kind, forearm_on_scan=round(behind, 1), wrist_tape=round(wrist_tape, 1),
                 wrist_width=round(float(np.ptp(sec[:, 0])), 1), wrist_depth=round(float(np.ptp(sec[:, 1])), 1),
                 dorsal_vs_scan_axes=np.round(dorsal, 3).tolist())
    growth, drop = P.FOREARM_GROWTH, P.FOREARM_DROP
    if real_forearm:
        ring = loops_at(loc, FOREARM_AT, 0.0)
        notes["forearm_tape"] = round(hull_perimeter(ring[0][1]), 1) if ring else None
    elif forearm:
        # only ever wider: the model leaves room on purpose. Shrunk to hand 2's real tape (k 0.78), it pressed up to
        # 1.7 mm into that forearm's carried middle; unscaled, it kept 0.5-1.8 mm clear
        k = forearm_scale(sec, forearm)
        growth, drop = P.FOREARM_GROWTH * k, P.FOREARM_DROP * k
        notes["forearm_model"] = f"x{k:.2f} for the measured {forearm:.0f} mm (unscaled: {model_tape(sec, 1.0):.0f})"
        if k > 1.8:
            notes["warning"] = "the forearm measure is far above what this wrist suggests: measure again 60 mm up"
    else:
        notes["forearm_model"] = f"unscaled, tape {model_tape(sec, 1.0):.0f} mm at {FOREARM_AT:.0f} (no --forearm)"
    # the thumb in the final frame (left-hand convention): where it leaves the palm, the web, where it ends
    x_root, palm, thumb = thumb_root(loc)
    y_web = (palm[:, 0].min() + thumb[:, 0].max()) / 2
    x_tip = x_root
    for x in np.arange(x_root, V[:, 0].max(), 2.0):
        if not any(p[:, 0].max() < y_web + 5.0 for _, p in loops_at(loc, x, 20.0)):
            break
        x_tip = x
    # grid: the forearm part starts at -FOREARM_LEN; room beyond the hand (and a modelled forearm) for the walls,
    # wings and a thumb rest
    half = np.abs(sec[:, 0] - sec[:, 0].mean()).max() * (1.0 + growth)
    y_lo = min(V[:, 1].min(), sec[:, 0].mean() - half) - 18.0
    y_hi = max(V[:, 1].max(), sec[:, 0].mean() + half) + 32.0
    x_max = float(V[:, 0].max())
    profile = dict(side=side, scale=scale, frame=frame, dorsal=np.round(dorsal, 6).tolist(),
                   real_forearm=bool(real_forearm), patch_holes=True,
                   x_range=[-110.0, 10.0 * math.ceil((x_max + 10.0) / 10.0)],
                   y_range=[5.0 * math.floor(y_lo / 5.0), 5.0 * math.ceil(y_hi / 5.0)],
                   x_end=X_END_MAX if x_max > X_END_MAX else None, thumb_rest=None, z_rosette=-200.0,
                   forearm_growth=growth, forearm_drop=drop, mount_set=True,
                   # thumb rest candidate (x0, x1, y_web): stage 2 decides whether the thumb needs it
                   thumb=[round(x_root - 15.0, 1), round(x_tip - 10.0, 1), round(float(y_web), 1)])
    if frame == "arm" and kind == "cap":
        profile["proximal"] = np.round(end, 4).tolist()
    notes.update(hand_length=round(x_max, 1), thumb_root=round(float(x_root), 1), thumb_tip=round(float(x_tip), 1))
    return profile, notes


# ---------------- stage 2: in a process that reads the new profile ----------------
def stage2():
    """Thumb rest and joint height, from the heightfields of the profile params was loaded with (its joint still
    far down, so no finger lane is cut short yet)."""
    import tray
    s = tray.surfaces()
    xs, ys = s["xs"], s["ys"]
    x0, x1, y_web = P.PROFILE["thumb"]
    # the thumb needs a rest when the plan outline leaves most of it unsupported (hand 2's stands off the palm: the
    # thumb-side rim sits low and the opening took the thin trough under it away)
    lanes, cut = tray.finger_lanes(s)
    K = tray.outline_mask(s, lanes, cut)
    under = s["hand"] & ((xs >= x0 + 15.0) & (xs <= x1 + 10.0))[:, None] & (ys < y_web)[None, :]
    held = float((K & under).sum() / max(under.sum(), 1))
    rest = [x0, x1, y_web] if held < 0.5 else None
    if rest:
        P.THUMB_REST = tuple(rest)
        s = tray.surfaces()
    # the shell prints standing on its pad face: the lowest underside behind the fingers sets it (fingers that
    # reach lower are cut short by finger_lanes)
    r = tray.build(s)
    B, T, C = r["shell"]
    body = (C > 0) & (B < T) & (xs < P.FUNNEL_FROM_X)[:, None]
    low = float(np.nanmin(np.where(body, B, np.nan)))
    # ... and deep enough for the knob's whole THREAD_LEN under the liner at the pivot. A forearm that stays level
    # (the demo hand's) set the pad only 6.5 mm under the liner there: 4.5 mm of thread
    room = float(tray.at(r, r["liner_bot"], *P.PIVOT)) - P.FLOOR_ABOVE_THREAD - P.THREAD_LEN
    # ... and low enough for the hand strap: it runs under the shell from wing to wing, over the mount plate, whose
    # top is Z_ROSETTE. A palm that hangs below the forearm (hand 3's, by 15 mm) otherwise puts the pad face right
    # in the strap's path
    import mount
    x0s, x1s = min(P.STRAPS["hand"]) - P.STRAP_W / 2, max(P.STRAPS["hand"]) + P.STRAP_W / 2
    plate = mount.plate_outline()
    under = np.zeros(B.shape, bool)
    for ang in ANGLES:
        under |= in_convex(plate, *plan_local(xs, ys, ang))
    path = (C > 0) & (B < T) & ((xs >= x0s) & (xs <= x1s))[:, None] & under
    strap = round(float(np.min(B[path])), 2) if path.any() else None
    z = float(min(math.floor(low) - P.ROSETTE_H / 2, math.floor(room) - P.ROSETTE_H / 2,
                  math.floor(strap - P.STRAP_GAP) if strap is not None else math.inf))
    print(json.dumps(dict(thumb_rest=rest, thumb_held=round(held, 2), lowest_underside=round(low, 2),
                          thread_room=round(room, 2), strap_path_low=strap, z_rosette=z,
                          paddle_room=paddle_room(Hd.build()["lower"], xs, ys, z))))


def plan_local(xs, ys, angle):
    """Grid cells in the mount's own plan coordinates at a rosette angle: u along the paddle, v across it."""
    X, Y = np.meshgrid(xs - P.PIVOT[0], ys - P.PIVOT[1], indexing="ij")
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    return c * X + s * Y, -s * X + c * Y


def in_convex(poly, u, v):
    """Cells inside a convex polygon (the plate's outline is a hull)."""
    if np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - np.roll(poly[:, 0], -1) * poly[:, 1]) < 0:
        poly = poly[::-1]
    inside = np.ones(u.shape, bool)
    for (ax, ay), (bx, by) in zip(poly, np.roll(poly, -1, axis=0)):
        inside &= (bx - ax) * (v - ay) - (by - ay) * (u - ax) >= 0
    return inside


def paddle_top(u, v):
    """Top of the stand-in paddle (mount.paddle) above its axis, nan where it has none: the grip's octagon, the
    throat, and the face with its guard (the guard's 8 mm taken for all of the face)."""
    import mount
    h, b0 = mount.HANDLE, P.BUTT_U
    grip = (u >= b0) & (u <= b0 + h["length"]) & (np.abs(v) <= h["w"] / 2)
    top = np.where(grip, h["t"] / 2 - np.clip(np.abs(v) - (h["w"] / 2 - h["c"]), 0, None), np.nan)
    face0 = b0 + h["length"] - 10
    t = (u - face0 + 8) / 28
    top = np.fmax(top, np.where((t >= 0) & (t <= 1) & (np.abs(v) <= 16 + 44 * t), 7.0, np.nan))
    qu = np.clip(np.abs(u - face0 - 130) - (132 - 47), 0, None)
    qv = np.clip(np.abs(v) - (97 - 47), 0, None)
    return np.fmax(top, np.where(np.hypot(qu, qv) <= 47, 8.0, np.nan))


def paddle_room(lower, xs, ys, z_rosette):
    """Least height between the hand's underside and the paddle's top, at each rosette angle, where the plate isn't
    between them: {angle: [mm, x]}. Below 0 the relaxed fingers rest on the paddle."""
    import mount
    z_axis = z_rosette + (P.JAW_APEX_Z - P.Z_ROSETTE) - mount.handle_b()
    plate = mount.plate_outline()
    out = {}
    for ang in ANGLES:
        u, v = plan_local(xs, ys, ang)
        gap = np.where(np.isfinite(lower) & ~in_convex(plate, u, v), lower - z_axis - paddle_top(u, v), np.nan)
        if np.isfinite(gap).any():
            i, j = np.unravel_index(np.nanargmin(gap), gap.shape)
            out[ang] = [round(float(gap[i, j]), 1), round(float(xs[i]))]
    return out


# ---------------- stage 3: build ----------------
def run(script, profile_path, *args):
    # the steps print paths, which on Windows a pipe would otherwise encode in the ANSI code page
    env = dict(os.environ, PADDLEUP_HAND=str(profile_path), PYTHONIOENCODING="utf-8")
    r = subprocess.run([sys.executable, "-W", "ignore", script, *args], cwd=CAD, env=env, capture_output=True,
                       text=True, encoding="utf-8", errors="replace")
    return r.returncode, r.stdout + r.stderr


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scan")
    ap.add_argument("--side", choices=("left", "right"), required=True)
    ap.add_argument("--name")
    ap.add_argument("--dir", help="where profile, work files and 3MFs go (default hands/NAME)")
    ap.add_argument("--forearm", type=float, help="tape measure round the forearm 60 mm behind the wrist, mm")
    ap.add_argument("--wrist", type=float, help="caliper width of the wrist at its narrowest point, mm: scales the "
                                                "scan to it (for scans whose own scale is off)")
    ap.add_argument("--scale", type=float, help="scan units to mm, if its size misleads")
    ap.add_argument("--analyse", action="store_true")
    ap.add_argument("--stage2", action="store_true", help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.stage2:
        return stage2()
    t0 = time.time()
    scan = Path(a.scan).resolve()
    name = a.name or scan.stem.replace(" ", "_")
    profile, notes = analyse(scan, a.side, a.scale, a.forearm)
    if a.wrist:
        # the frame doesn't depend on the scale: once more with the one that makes the wrist the caliper's width
        profile, notes = analyse(scan, a.side, notes["unit_scale"] * a.wrist / notes["wrist_width"], a.forearm)
    print("scan:", json.dumps(notes))
    print("profile (stage 1):", json.dumps(profile))
    if a.analyse:
        return
    from make_3mf import bambu_profiles
    bambu_profiles()                            # missing Bambu Studio presets stop it now, not after the build
    d = Path(a.dir).resolve() if a.dir else ROOT / "hands" / name
    d.mkdir(parents=True, exist_ok=True)
    profile.update(name=name, scan=str(scan), work=str(d / "work"), out=str(d), tag=f"_{name}")
    path = d / "profile.json"
    path.write_text(json.dumps(profile, indent=1), encoding="utf-8")
    code, out = run("formfit.py", path, str(scan), "--side", a.side, "--stage2")
    if code:
        sys.exit(f"stage 2 failed:\n{out}")
    found = json.loads(out.strip().splitlines()[-1])
    print("stage 2:", json.dumps(found))
    profile.update(thumb_rest=found["thumb_rest"], z_rosette=found["z_rosette"])
    for _ in range(3):
        path.write_text(json.dumps(profile, indent=1), encoding="utf-8")
        code, out = run("assemble.py", path, "0")
        if "below its pad face" not in out:
            break
        profile["z_rosette"] -= 1.0              # a wing or the wall's end still reaches lower: one more mm
    print(out.strip())
    if code:
        sys.exit("assemble.py failed")
    for extra in ((), ("pla",)):
        code, out = run("make_3mf.py", path, *extra)
        print(out.strip())
        if code:
            sys.exit("make_3mf.py failed")
    shift = found["z_rosette"] - profile["z_rosette"]          # the build loop may have lowered the joint since
    print(f"\ndone in {(time.time() - t0) / 60:.1f} min:\n"
          f"  {d / f'paddleup_{name}.3mf'}  (PETG + TPU 95A)\n  {d / f'paddleup_{name}_pla.3mf'}  (PLA + TPU 95A)\n"
          f"hand strap: {strap_note(found['strap_path_low'], profile['z_rosette'])}\n"
          f"{finger_note(found['paddle_room'], shift)}\n"
          f"scale check: the scan's wrist is {notes['wrist_width']} mm wide at its narrowest point. A caliper across "
          f"yours should read the same within 1 mm; if not, run again with --wrist <your caliper width>")


def strap_note(path_low, z_rosette):
    if path_low is None:
        return "the shell does not reach over the mount plate where the strap runs"
    return f"{path_low - z_rosette:.1f} mm between the shell and the mount plate"


def finger_note(room, shift):
    """One line on the relaxed fingers over the paddle, from stage 2's paddle_room ({angle: [mm, x]}), after the
    build loop lowered the joint another `shift` mm."""
    r = {int(a): (m + shift, x) for a, (m, x) in room.items()}
    m0, x0 = r.get(0, (math.inf, None))
    if m0 >= 0:
        return "fingers: they clear the paddle at 0 deg" + (f" by {m0:.0f} mm" if math.isfinite(m0) else "")
    sides = []
    for sign, name in ((1, "toward the little finger"), (-1, "toward the thumb")):
        ok = [a for a in ANGLES if a * sign > 0 and r.get(a, (math.inf, None))[0] >= 0]
        sides.append(f"from {min(ok, key=abs):+d} deg {name}" if ok else f"nowhere up to 45 deg {name}")
    head = ("just touch the paddle's top" if m0 > -1 else
            f"reach {-m0:.0f} mm below the paddle's top, so they rest on its face")
    return f"fingers: at 0 deg the relaxed fingertips {head} (x {x0}); they clear it {' and '.join(sides)}"


if __name__ == "__main__":
    main()

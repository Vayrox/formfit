"""Paddle mount: rosette plate with the clamp saddle, rosette rings, clamp cap, knob screw, thumbscrews.

Local frame of the mount: origin on the rosette axis (P.PIVOT), u along the paddle, v across it,
z is the hand frame's z. place() turns the mount by the rosette angle (+ = toward the little finger,
- = toward the thumb) and moves it under the tray. Print orientations are noted per part.
"""
import math

import manifold3d as mf
import numpy as np

import meshlib as M
import params as P
import sdf as S

H = P.ROSETTE_H
Z_TRAY_ROOT = P.Z_ROSETTE + H / 2          # root plane of the cradle's ring = the shell's pad face
Z_ROOT = P.Z_ROSETTE - H / 2               # root plane of the mount's ring
T_TIP = 0.35
Z_TOP = P.Z_ROSETTE                        # plate top: 1 mm under the pad face, the ring's teeth stand above it
Z_SEAT = Z_ROOT - P.RING_BASE              # floor of the ring seat
Z_PLATE_BOT = Z_TOP - P.PLATE_T            # knob seat
Z_JAW = P.JAW_APEX_Z - P.SADDLE_V          # the saddle's split face; the cap's face stands the gap below it
U0, U1 = P.CLAMP_U
U_SCREW = (U0 + U1) / 2
PLATE_HALF_W = 28.0                        # plate radius around the rosette, angle ticks on its rim
# Outer form (v5, 2026-10-29): the v4 clamp held firm, but it looked boxy, nothing flush: bosses stuck out of
# the saddle as pipes, the cap was a slab wider than the saddle. Now saddle and cap meet the gap equally wide,
# the lugs are columns flush with the plate's rim and the knobs continue them; everything blends with fillets.
LUG_R = 9.0                                # thumbscrew lugs, as wide as the knob heads they line up with
SPLIT_HALF_W = 28.5                        # saddle and cap at the gap: 5.6 mm outside the saddle's V
BLEND_PLATE, BLEND_LUG, BLEND_CAP = 20.0, 12.0, 10.0      # fillet sizes of the smooth unions (sdf.smin)
CAP_BOAT_R = 12.0                          # the cap's ends round off below the 7 mm the handle bears on
CAP_T = 10.0                               # cap lugs: the thumbscrew heads bear on their flat ends
CAP_HOLE_CLEAR = 0.25                      # radial, screw in cap: 0.5 let the screws wobble (test 2026-10-28)
LEAD = 1.5                                 # 45 deg lead-ins where the handle enters and leaves the jaws
# the handle's channel through the mount's blends beyond the jaws: as wide as the lead-ins open, so they run
# into it instead of ending in solid material (that left a pocket at each end of the v5 jaw, photo 2026-10-29).
# 1.6, not 1.5: its roof then prints at 7.4 mm, on a layer boundary
PATH_CLEAR = 1.6
KNOB_H = 14.0
# Stand-in handle for renders and the collision check: the test paddle's (a BAGAIL), measured 2026-10-28. Bevel
# legs of 6 give the 4 1/4" grip its listing states.
HANDLE = dict(w=33.5, t=27.8, c=6.0, butt=(36.5, 32.75), flare=12.0, length=130.0)


def along_u(m, u0):
    """A prism built along +z (profile in (v, z')) -> lay it along +u starting at u0.
    Profile coordinates: x = v, y = z (absolute)."""
    R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)     # (a, b, t) -> (t, a, b)
    return M.transform(m, R, (u0, 0, 0))


def octagon(w, t, c):
    """Handle section (v, z) about its axis: w across, t through the face, 45 deg bevels with legs c."""
    return np.array([(w / 2 - c, t / 2), (-w / 2 + c, t / 2), (-w / 2, t / 2 - c), (-w / 2, -t / 2 + c),
                     (-w / 2 + c, -t / 2), (w / 2 - c, -t / 2), (w / 2, -t / 2 + c), (w / 2, t / 2 - c)])


def handle_b(w=HANDLE["w"], t=HANDLE["t"], c=HANDLE["c"]):
    """Apex-to-axis distance of an octagonal handle in a 90 deg V: its bevels lie flat on the flanks."""
    return (w + t) / 2 - c


def cap_face_z(b):
    """Height of the cap's split face when the jaws hold a handle with apex distance b."""
    return P.JAW_APEX_Z - 2 * b + P.CAP_V


def screw_len():
    """Thread under the thumbscrew head: with the smallest handle the tip stops 0.5 under the plate top."""
    return Z_TOP - 0.5 - cap_face_z(P.HANDLE_B[0]) + CAP_T


def jaw_cutter(prof, u0, u1, reach=None):
    """Groove of a V-jaw: convex profile (v, z) along u from u0 to u1, with 45 deg lead-ins LEAD deep at both
    ends. Each lead-in ends 0.3 inside the groove, never on its flanks. Without `reach` the lead-ins run out
    into the air past the jaw's ends (the cap). With reach = (behind, ahead) they open into a channel
    PATH_CLEAR wider than the groove that runs that far past the jaws (the mount's blends)."""
    cs = M.section(prof)
    L = u1 - u0

    def slab(d, z):
        return mf.Manifold.extrude(cs.offset(d, mf.JoinType.Miter), 0.01).translate((0, 0, z))
    groove = mf.Manifold.extrude(cs, L + 2).translate((0, 0, -1))
    if reach is None:
        back, ahead = [slab(LEAD + 1, -1)], [slab(LEAD + 1, L + 1)]
    else:
        e = PATH_CLEAR - LEAD                      # the flare is as wide as the channel this far past the jaw
        back = [slab(PATH_CLEAR, -reach[0]), slab(PATH_CLEAR, -e)]
        ahead = [slab(PATH_CLEAR, L + e), slab(PATH_CLEAR, L + reach[1])]
    lead_in = mf.Manifold.batch_hull(back + [slab(-0.3, LEAD + 0.3)])
    lead_out = mf.Manifold.batch_hull([slab(-0.3, L - LEAD - 0.3)] + ahead)
    return along_u(groove + lead_in + lead_out, u0)


# ---------------- parts ----------------
LUGS = [(U_SCREW, s * P.CAP_SCREW_V) for s in (1, -1)]


def plate_outline():
    """Plan of the plate: the rosette disc, the lugs on its widest line (flush with the rim), and front corners
    3 mm ahead of the jaws that still leave 3.7 mm outside the saddle's V at the split face."""
    circles = [M.circle(PLATE_HALF_W, 192)] + [M.circle(LUG_R, 96, c) for c in LUGS]
    circles += [M.circle(14.0, 96, (U1 + 3 - 14.0, s * 18.0)) for s in (1, -1)]
    return np.asarray(mf.CrossSection.batch_hull([M.section(c) for c in circles]).to_polygons()[0])


def lug_field(u, v):
    return np.minimum(*[np.hypot(u - cu, v - cv) - LUG_R for cu, cv in LUGS])


def mount_part():
    """Rosette plate + clamp saddle (PETG), one cast-looking form: the saddle is a block as wide as the gap that
    flares into the plate, the lugs are columns flush with the rim. Prints upside down: plate top with the teeth
    on the bed. The saddle's V then opens upward; nothing overhangs but the ring seat's floor (P.SEAT_RELIEF)."""
    rim_poly = plate_outline()
    us, vs = S.axis(-PLATE_HALF_W - 2, U1 + 5, U0), S.axis(-44.0, 44.0, 0.0)
    zs = S.axis(Z_JAW - 1.5, Z_TOP + 1.5, Z_JAW)
    u, v, z = us[:, None, None], vs[None, :, None], zs[None, None, :]
    rim = S.convex_sdf(rim_poly, u, v)
    plate = S.round_isect(rim, Z_PLATE_BOT - z, 2.5)
    saddle = S.round_isect(np.abs(v) - SPLIT_HALF_W, np.abs(u - U_SCREW) - (U1 - U0) / 2, 6.0)
    f = S.smin(S.smin(plate, saddle, BLEND_PLATE), lug_field(u, v), BLEND_LUG)
    f = np.maximum(f, rim)                                   # the blends never bulge past the rim
    f = S.round_isect(f, Z_JAW - z, 2.5)
    f = np.maximum(np.maximum(f, z - Z_TOP), (rim + z - Z_TOP + 1.0) / math.sqrt(2))     # bed face, 1 mm chamfer
    body = S.mesh(f, us, vs, zs)
    # upper V-jaw: flanks from the roof down past the split face
    a, r, d = P.JAW_APEX_Z, P.JAW_ROOF, P.SADDLE_V + 3
    prof = np.array([(-r, a - r), (r, a - r), (d, a - d), (-d, a - d)])
    # the handle's path behind and ahead of the jaws stays clear of the blends
    body = body - jaw_cutter(prof, U0, U1, reach=(U0 - P.BUTT_U, 10))
    # 12-sided seat for the loose rosette ring around a hub (corner on +u, like the shell's seat)
    body = body - M.transform(ring_seat(Z_TOP + 1 - Z_SEAT), M.rot_x(180), (0, 0, Z_SEAT))
    body = body - M.cyl(P.KNOB_THREAD[0] / 2 + 0.4, Z_PLATE_BOT - 1, Z_TOP + 1)
    # threaded holes for the cap thumbscrews, through to the plate top: the longer the thread, the bigger
    # the handle range (vertical, printed as part of this piece)
    for cu, cv in LUGS:
        h = M.thread_hole(*P.CAP_SCREW, Z_JAW - 0.5, Z_TOP + 1, clearance=P.THREAD_CLEAR, sink=(1.5, 0.0))
        body = body - h.translate((cu, cv, 0))
    # angle ticks on the back rim: every 15 deg over +-45, 0 deg double
    ticks = []
    for k in range(-3, 4):
        a = math.radians(180 - 15 * k)
        c = (PLATE_HALF_W * math.cos(a), PLATE_HALF_W * math.sin(a))
        w = 1.6 if k == 0 else 0.9
        tick = M.extrude_z(M.rounded_rect(1.6, w, 0.2), Z_PLATE_BOT + 1.5, Z_TOP - 1.5)
        ticks.append(M.transform(tick, M.rot_z(math.degrees(a)), (c[0], c[1], 0)))
    return body - M.union(ticks)


def cap_part(b=None):
    """Lower V-jaw (PETG): a keel as wide as the saddle at the gap, tapering at 45 deg and rounding off at both
    ends like a hull, with the lugs flush on its sides; the knobs bear on the lugs' flat ends and continue them.
    Placed for a handle with apex distance b (default: the stand-in). Prints split face down: the V's flanks
    are 45 deg overhangs and its apex a 2 mm bridge."""
    zc = cap_face_z(handle_b() if b is None else b)
    za, seat, bottom = -P.CAP_V, -CAP_T, -P.CAP_V - 3      # own frame: split face at z = 0
    us, vs, zs = S.axis(U0 - 3, U1 + 4, U0), S.axis(-44.0, 44.0, 0.0), S.axis(bottom - 2, 1.5, 0.0)
    u, v, z = us[:, None, None], vs[None, :, None], zs[None, None, :]
    rim = S.convex_sdf(plate_outline(), u, v)
    hull = S.round_isect(np.abs(u - U_SCREW) - (U1 - U0) / 2, bottom - z, CAP_BOAT_R)
    keel = S.round_isect((np.abs(v) - SPLIT_HALF_W - z) / math.sqrt(2), hull, 2.5)
    lugs = np.maximum(lug_field(u, v), seat - 0.5 - z)     # cut back to the seat below
    f = np.maximum(S.smin(keel, lugs, BLEND_CAP), rim)
    body = S.mesh(S.chamfer_isect(f, z, 1.0), us, vs, zs)    # bed face, 1 mm chamfer
    d = P.CAP_V + 3
    body = body - jaw_cutter(np.array([(-1, za + 1), (1, za + 1), (d, za + d), (-d, za + d)]), U0, U1)
    for cu, cv in LUGS:
        body = body - M.cyl(P.CAP_SCREW[0] / 2 + CAP_HOLE_CLEAR, seat - 1, 1, center=(cu, cv))
        # the knob's flat seat, and room around the knob to turn it
        body = body - M.cyl(LUG_R + 0.5, seat - 20, seat, center=(cu, cv))
    return body.translate((0, 0, zc))


def rosette_ring(rib_h=P.RIB_H, rib_from=P.RIB_FROM, notches=0):
    """Loose tooth ring (PETG), the same part on both sides of the joint. Prints teeth up on its flat back.
    Own frame: back at z = 0, tooth roots at RING_BASE. The tips sit a quarter tooth off the corners of the
    12-sided rim, so a ring turned over meshes with one that is not when both rims stand the same way.
    Test rings (P.RING_TEST) get other ribs and `notches` cuts in rim corners on the teeth side."""
    rim = M.extrude_z(M.ngon(P.RING_KEY, 12), 0, P.RING_BASE) + crush_ribs(rib_h, rib_from)
    teeth = M.rosette(P.ROSETTE_R[0] - 0.3, P.ROSETTE_R[1], P.ROSETTE_TEETH, H, P.RING_BASE, up=True,
                      t_tip=T_TIP, base=0.5, phase=0.25)
    ring = rim + teeth - M.cyl(P.ROSETTE_R[0], -1, P.RING_BASE + H + 1, n=160)
    for k in range(notches):
        notch = M.box(20.6, 23.0, -0.4, 0.4, P.RING_BASE - 0.5, P.RING_BASE + 1.0)     # outside the teeth
        ring = ring - M.transform(notch, M.rot_z(30 * k))
    return ring


def crush_ribs(rib_h=P.RIB_H, z0=P.RIB_FROM):
    """One rib per flat of the rim, 3.5 mm off its middle toward alternating corners: six ribs bear when the
    ring tries to turn one way, six the other way. Each rib ramps in over 0.4 mm from z0 so it starts straight."""
    b = 0.5                                       # half width at the base
    pts = [(u, v, z) for z in (z0, z0 + 0.4, P.RING_BASE) for u in (-0.3, 0.0) for v in (-b, b)]
    pts += [(rib_h, 0.0, z) for z in (z0 + 0.4, P.RING_BASE)]
    rib = mf.Manifold.hull_points(np.array(pts, dtype=float))
    return M.union([M.transform(rib.translate((P.RING_KEY, 3.5 * (-1) ** k, 0)), M.rot_z(15 + 30 * k))
                    for k in range(12)])


def ring_seat(mouth):
    """Cutter for a ring's 12-sided seat in the ring's frame: its back at z = 0, the seat's mouth toward -z
    (the cutter reaches `mouth` out that way), the floor SEAT_RELIEF beyond the back. The ring's back bears on
    two 45 deg flares: the wall closes in onto the rim's corners, the hub widens under the bore's edge.
    They print as plain overhangs, while the floor is a long bridge that hangs and sags (P.SEAT_RELIEF)."""
    d = P.SEAT_RELIEF
    w_wall = P.RING_KEY - P.SEAT_KEY               # the flares start where they meet the seat's wall and hub
    w_hub = P.HUB_R - P.ROSETTE_R[0]
    flare = mf.Manifold.batch_hull([M.extrude_z(M.ngon(P.SEAT_KEY, 12), w_wall - 1e-3, w_wall),
                                    M.extrude_z(M.ngon(P.RING_KEY - d, 12), d - 1e-3, d)])
    outer = M.extrude_z(M.ngon(P.SEAT_KEY, 12), -mouth, w_wall) + flare
    hub = M.cyl(P.HUB_R, -mouth - 1, w_hub) + M.cone(P.HUB_R, P.ROSETTE_R[0] + d + 0.5, w_hub, d + 0.5)
    return outer - hub


def mount_ring():
    """The mount's ring in its seat, teeth up (mount frame)."""
    return rosette_ring().translate((0, 0, Z_SEAT))


def cradle_ring():
    """The cradle's ring in the shell's seat, turned over (teeth down), at the pivot (hand frame)."""
    return M.transform(rosette_ring(), M.rot_x(180), (P.PIVOT[0], P.PIVOT[1], Z_TRAY_ROOT + P.RING_BASE))


def knob_screw(thread_top):
    """Rosette knob with its M16 screw (PETG). Prints knob down, screw up. The screw stops 1 mm short
    of the blind thread in the tray (thread_top = top of that hole)."""
    z_seat = Z_PLATE_BOT
    head = M.knob(P.KNOB_R, z_seat - KNOB_H, z_seat, n_scallops=10, scallop_r=3.5, chamfer=1.5)
    shaft = M.threaded_rod(*P.KNOB_THREAD, z_seat - 0.5, thread_top - 1.0, chamfer=(False, True))
    return head + shaft


def thumbscrew(b=None):
    """M10 thumbscrew for the cap (PETG), head under the cap's lug. Prints head down."""
    z_seat = cap_face_z(handle_b() if b is None else b) - CAP_T
    head = M.knob(9.0, z_seat - 10.0, z_seat, n_scallops=8, scallop_r=2.0, chamfer=1.0)
    shaft = M.threaded_rod(*P.CAP_SCREW, z_seat - 0.5, z_seat + screw_len(), chamfer=(False, True))
    return head + shaft


def paddle(face_roll=0.0):
    """Stand-in paddle for renders: the HANDLE octagon with its butt flare, 190 x 260 mm face, 14 mm thick.
    The butt sits at P.BUTT_U, the bevels on the saddle's flanks. face_roll 0 = face parallel to the palm."""
    h, b0 = HANDLE, P.BUTT_U
    grip = M.extrude_x(octagon(h["w"], h["t"], h["c"]), b0 + h["flare"] - 2, b0 + h["length"])
    # the flare ends 0.2 inside the grip, so its flanks cross the grip's instead of running into them
    flare = mf.Manifold.batch_hull([M.extrude_x(octagon(*h["butt"], h["c"] + 1), b0, b0 + 3),
                                    M.extrude_x(octagon(h["w"] - 0.4, h["t"] - 0.4, h["c"]),
                                                b0 + h["flare"], b0 + h["flare"] + 0.01)])
    face0 = b0 + h["length"] - 10
    face = M.extrude_z(M.rounded_rect(260, 190, 45, center=(face0 + 130, 0)), -7, 7)
    guard = M.extrude_z(M.rounded_rect(264, 194, 47, center=(face0 + 130, 0)), -8, 8) -         M.extrude_z(M.rounded_rect(258, 188, 44, center=(face0 + 130, 0)), -9, 9)
    throat = M.extrude_z(np.array([(face0 - 8, -16), (face0 + 20, -60), (face0 + 20, 60), (face0 - 8, 16)]), -7, 7)
    p = grip + flare + face + guard + throat
    return M.transform(p, M.rot_x(face_roll), (0, 0, P.JAW_APEX_Z - handle_b()))


# ---------------- placing ----------------
def place(m, angle):
    return M.transform(m, M.rot_z(angle), (P.PIVOT[0], P.PIVOT[1], 0))


def assembly(angle=0.0, face_roll=0.0, with_paddle=True, thread_top=-21.0):
    parts = dict(mount=mount_part(), ring=mount_ring(), cap=cap_part(), knob=knob_screw(thread_top))
    ts = thumbscrew()
    parts["screws"] = ts.translate((U_SCREW, P.CAP_SCREW_V, 0)) + ts.translate((U_SCREW, -P.CAP_SCREW_V, 0))
    if with_paddle:
        parts["paddle"] = paddle(face_roll)
    # the knob turns on its own thread, not with the mount: keep its thread in phase with the tray's
    return {k: place(v, 0.0 if k == "knob" else angle) for k, v in parts.items()}


if __name__ == "__main__":
    import time
    t0 = time.time()
    a = assembly()
    for k, m in a.items():
        bb = np.round(m.bounding_box(), 1)
        print(f"{k:7s} {m.num_tri():7d} tris  vol {m.volume()/1000:6.1f} cm3  bbox {bb.tolist()}  status {m.status()}")
        M.export(m, P.WORK / f"asm_{k}.stl")
    # interference checks between parts that touch in use
    names = list(a)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            v = (a[names[i]] ^ a[names[j]]).volume()
            if v > 0.5:
                print(f"  overlap {names[i]} / {names[j]}: {v:.1f} mm3")
    print(f"{time.time()-t0:.1f} s")

"""PaddleUp FormFit: every dimension in one place (mm, degrees).

Hand frame (from the scan): origin = centre of the wrist cut, +x from the wrist into the hand,
+z dorsal (back of the hand), +y across the hand. The evaluator's scan is a LEFT hand, thumb at -y.
"""
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# ---------------- whose hand ----------------
# A hand is a profile: its scan and what the scan needs (units, side, frame, grid, where the cradle stops, the
# joint's height). The two hands the cradle was developed on are written out here; formfit.py works out a new
# hand's profile from its scan and saves it as JSON. PADDLEUP_HAND names one of these or the path of such a JSON.
# A right hand is mirrored into a left one on loading, so every rule below (thumb at -y) holds, and the shell and
# liner are mirrored back at the end.
HANDS = {
    # the brief's evaluator: a LEFT hand cut flat at the wrist, scan +z = back of the hand
    "evaluator": dict(scan="scan_download/PickleballHand.stl", side="left", scale=1.0, frame="cut",
                      dorsal=(0.0, 0.0, 1.0), real_forearm=False, patch_holes=False,
                      x_range=(-110.0, 140.0), y_range=(-75.0, 60.0), x_end=None, thumb_rest=None,
                      z_rosette=-35.0, work="work", out="out", tag="", mount_set=True),
    # hand 2: a RIGHT hand with ~17 cm of real forearm, scanned with Structure Capture and the front TrueDepth
    # camera, OBJ in metres; a caliper matched it (wrist 57 / 57.1 mm). The palm faced the phone, which looks along
    # -z. The fingers reach x 179; the thumb stands out to y -77 (its rest further), the wings to +57. Its cradle
    # takes the evaluator's printed mount set.
    "hand2": dict(scan="scan_lucas/scan_2026-10-31_132423/Model_(2026-10-31_132423).obj", side="right",
                  scale=1000.0, frame="arm", dorsal=(0.0, 0.0, -1.0), real_forearm=True, patch_holes=True,
                  x_range=(-110.0, 190.0), y_range=(-100.0, 65.0), x_end=150.0, thumb_rest=(55.0, 108.0, -49.0),
                  z_rosette=-44.0, work="work_lucas", out="out", tag="_lucas", mount_set=False),
}
HAND = os.environ.get("PADDLEUP_HAND", "evaluator")
if HAND in HANDS:
    PROFILE, PROFILE_FILE = dict(HANDS[HAND], name=HAND), None
elif HAND.endswith(".json"):
    PROFILE_FILE = Path(HAND).resolve()
    PROFILE = json.loads(PROFILE_FILE.read_text(encoding="utf-8"))
else:
    raise ValueError(f"unknown PADDLEUP_HAND {HAND!r}")
NAME = PROFILE["name"]
SCAN = ROOT / PROFILE["scan"]               # an absolute path stays as it is
WORK = ROOT / PROFILE.get("work", f"hands/{NAME}/work")
OUT = ROOT / PROFILE.get("out", f"hands/{NAME}")
TAG = PROFILE.get("tag", f"_{NAME}")        # file name suffix of everything this hand produces
SCAN_SCALE = PROFILE["scale"]               # scan units -> mm
MIRROR = PROFILE["side"] == "right"         # right hand: build it as a left hand, mirror the cradle back
# hand frame from the flat wrist cut ("cut") or from the forearm's axis ("arm": origin in the narrowest section)
FRAME = PROFILE["frame"]
SCAN_DORSAL = tuple(PROFILE["dorsal"])      # toward the back of the hand, in scan coordinates
REAL_FOREARM = PROFILE["real_forearm"]      # the scan has the forearm: use it instead of the FOREARM_* continuation
PATCH_HOLES = PROFILE["patch_holes"]
MOUNT_SET = PROFILE["mount_set"]            # its 3MF carries the mount set (hand 2's cradle takes the evaluator's)
HOLE_PATCH = 80.0               # scan holes up to this perimeter get closed (hand 2's open forearm end is 910)

# heightfield grid of the hand (hand frame)
GRID = 0.5                      # mm per cell
X_RANGE = tuple(PROFILE["x_range"])         # the forearm part starts at -FOREARM_LEN
Y_RANGE = tuple(PROFILE["y_range"])         # room for the thumb (and its rest) and the strap wings

# forearm: the scan stops at the wrist, so the cuff continues the wrist section, widening proximally
FOREARM_LEN = 95.0              # how far the cuff reaches up the forearm
# the cradle stops here toward the fingers (None: where the hand ends). Hand 2's relaxed fingers reach x 179: the
# whole hand would make a 275 mm shell, longer than the 256 mm bed; the fingertips hang over the front edge instead
X_END = PROFILE["x_end"]
# The shell must not reach below its pad face (see Z_ROSETTE): wherever a fingertip curls down deeper, the cradle
# stops in front of it and the finger hangs over the edge. The front is one arc (FRONT_R) under all the cut lanes;
# where it cuts through the liner, the TPU thins to EDGE_TPU, rounded over END_ROUND
END_ROUND = 3.0
# Behind the wrist the forearm hardly widens but deepens on the palm side (flexor muscles). Hand 2's scan, measured
# out to x -95: 29 % wider, palm side 15 mm lower (20.9 -> 36.3 mm below the section centroid, +74 %). A uniform
# 20 % would have pressed that forearm 12 mm into the floor at the forearm strap. Scaled across and over the back by
# GROWTH, below the centroid by DROP, the section encloses hand 2's real forearm to within 1.4 mm (x -30, ulnar edge;
# FOREARM_EXTRA_CLEAR takes 1 mm of it). DROP 0.90, not hand 2's 0.75: the evaluator's wrist is shallow (28 mm deep,
# hand 2's 42), so hand 2's drop scaled by the evaluator's girth (141 / 161 mm) is 13.5 mm at x -95, and 0.90 gives
# 13.2. A slimmer forearm just lies in with air beneath it.
# A tape measure round the forearm at the strap scales both for a scan that ends at the wrist (formfit.py).
FOREARM_GROWTH = PROFILE.get("forearm_growth", 0.35)    # section scale at FOREARM_LEN across and over the back
FOREARM_DROP = PROFILE.get("forearm_drop", 0.90)        # ... and below the centroid (palm side)
FOREARM_EXTRA_CLEAR = 1.0       # soft tissue swells and moves: extra room on the forearm
WRIST_ROUND = 40.0              # disk rolled along the arm over the wrist: no crease where the scan ends

# layers between skin and outside (normal offsets from the scanned surface)
CLEAR = 0.3                     # skin to liner (the scan is sub-mm; TPU gives a little)
LINER_T = 3.0                   # TPU 95A liner (3.5 weighed 6 g more and printed 30 min longer)
SHELL_T = 2.2                   # PETG shell: still stiffer than a 3.2 mm thermoplastic splint (E * t^3)

# rim: how high the tray walls hug the hand, measured from the hand's widest line downwards
RIM_BELOW_EQUATOR = 4.0         # ulnar side and fingers
RIM_BELOW_EQUATOR_THUMB = 12.0  # radial side stays lower so the thumb is free
# a thumb that stands off the palm gets a rest: from x0 to x1 (just past its end joint), on the thumb side of y_web
# (the gap to the index finger), its walls reach as high as the fingers' and it ends in a round edge. None: free
THUMB_REST = tuple(PROFILE["thumb_rest"]) if PROFILE["thumb_rest"] else None

# outside of the shell: a ball this big rolls along the underside, so finger bumps blend into one form
# (20 filled the dips between the finger pockets with 6 g of PETG and a 15 mm tongue past the fingertips)
OUTER_SMOOTH = 10.0
# a gaussian this wide (mm) takes the flat facets of the grid off skin, liner and shell; they move at most
# 0.05 mm toward the hand (fields.soften)
SOFTEN = 0.5
# proximal end of the cuff: the walls run out over this length instead of stopping square
END_TAPER = 18.0
# the TPU liner wraps over the top of the PETG rim so no hard edge touches the skin
BEAD_T = 1.5
# radius of the liner's edge where the inside of a wall meets that bead
WALL_EDGE_R = 1.5
# plan outline: one calm line instead of the scan's contour. A disk of OUTLINE_R rolls inside the walls (thin parts
# such as a thumb channel go, corners round off), the edge is smoothed by OUTLINE_SMOOTH and set OUTLINE_INSET inside
# where the walls end by themselves
OUTLINE_R = 11.0
OUTLINE_SMOOTH = 1.5
OUTLINE_INSET = 1.0
# a cut front (hand 2's fingers) runs on one arc of this radius instead of stepping from lane to lane
FRONT_R = 120.0
# where the outline cuts through the liner (not along a rim), the TPU's top edge rounds off over END_ROUND and keeps
# this much over the PETG at the very edge
EDGE_TPU = 1.0

# ---------------- paddle mount ----------------
# rosette joint (Hirth-style face teeth) under the distal forearm; the knob screw comes from below,
# behind the paddle butt, so it is free at every angle
PIVOT = (-15.0, -2.0)           # rosette axis (x, y) in the hand frame
# mean plane of the teeth. The shell prints standing on its pad face (1 mm above), so nothing of the tray may
# reach below that. Forearms deepen toward the elbow: hand 2's end at x -95 hangs at -42.9, the evaluator's
# (FOREARM_DROP) puts the shell's underside at -33.5 there. At -29 (with a forearm model that barely deepened) it
# reached 5.4 mm below the pad face
Z_ROSETTE = PROFILE["z_rosette"]
ROSETTE_R = (10.7, 20.0)        # tooth ring inner / outer radius
ROSETTE_TEETH = 24              # 15 deg per step
ROSETTE_H = 2.0                 # tooth height
# The teeth sit on two identical loose rings, printed teeth up on their flat back. Printed tips down as
# part of the shell and the mount they tore off the bed (test print 2026-10-27). Each ring sits in a
# 12-sided seat around a hub; the knob clamps the stack.
RING_BASE = 1.8                 # ring thickness under the tooth roots = how deep its back sits in the seat
# Both seats open toward the bed in print (shell pad face down, mount upside down), so their floors print as
# ~35 mm bridges. On the v2 test those strands hung and sagged up to ~1 mm and the cradle's ring stood proud on
# them (2026-10-28). The ring's back now bears on 45 deg flares at its rim corners and its bore edge
# (mount.ring_seat); the bridged floor stands this far behind the back, out of the way.
SEAT_RELIEF = 1.0
SEAT_KEY = 21.15                # inradius of the 12-sided seat in the shell and the mount
RING_KEY = 21.0                 # inradius of the ring's rim. Alone, its 0.15 play let the ring turn ~1.5 deg (test 2026-10-28)
# Crush ribs on the rim stand 0.27 proud of the seat wall in CAD. The 0.42 mm wall line rounds their tips,
# so about 0.24 is left in print (measured in the G-code). The ring presses in without play.
RIB_H = 0.42
RIB_FROM = 0.2                  # height on the ring (back = 0) where each rib starts its 0.4 mm ramp
# The first ribs (0.30 from 0.4) held the ring firm in the v2 test mount but let it wobble in the v3 disc
# (2026-10-28). In the mount it sits 1 mm below the plate top, so the ribs grip walls 1-2.5 mm off the bed. In
# the cradle's seat it is flush with the pad face: the ribs grip only the layers next to the bed, and the first
# is printed 0.19 wider (elephant-foot compensation). Three test rings started their ribs 0.2 lower and tried
# three heights, told apart by 1-3 notches; the highest fit best in the test disc (2026-10-29) and is the ring now.
RING_TEST = ((0.30, 0.2), (0.36, 0.2), (0.42, 0.2))     # (rib height, rib start) per test ring
HUB_R = 10.5                    # hub inside the ring (the ring bore is ROSETTE_R[0]); holds the M16 in the shell
PAD_R = 26.0                    # flat pad face around the seat: the shell stands on it when printed
KNOB_THREAD = (16.0, 2.0)       # printed M16 x 2
KNOB_R = 17.0
THREAD_CLEAR = 0.4              # radial play of printed threads (0.25 turned stiff in PLA)
FLOOR_ABOVE_THREAD = 2.0        # PETG left between the blind thread and the liner
# the blind thread reaches at most this far up from the pad face: as deep as the evaluator's (7.48), so one knob
# fits every cradle. A deeper pad stays solid above it
THREAD_LEN = 7.5

# clamp around the paddle handle: two 90 deg V-jaws, the saddle under the mount plate and a cap that two
# thumbscrews pull up. An octagonal handle lays its four bevels flat on the flanks, whatever its size, and
# cannot roll; round and oval handles bear on four lines. One clamp fits most paddles, no sleeves.
# The first clamp (round 40 mm bore for slit TPU sleeves S/M/L) sat on the butt flare and could not press
# the test paddle's BAGAIL handle (33.5 x 27.8 mid-grip, 36.5 x 32.75 at the butt) at all (2026-10-28).
BUTT_U = 22.0                   # paddle butt from the pivot: just clear of the knob (KNOB_R)
CLAMP_U = (47.0, 97.0)          # clamp along the paddle axis: the butt flare stays free in front of it
# where the saddle's flanks would meet; a handle's axis hangs b below it. The mount is one part: it moves with
# the joint (the evaluator's -38.5)
JAW_APEX_Z = Z_ROSETTE - 3.5
JAW_ROOF = 5.5                  # the saddle's V is cut flat this far under its apex: no handle's top flat reaches it
# flank depth of the saddle's V, apex to split face ... 22.9, not 23: the split face then prints at 26.4 mm, on a
# layer boundary. At 26.5 the slicer cut the 0.2 mm layer right through it and printed the last layer in shreds
# wherever the mesh stood a hundredth higher (v5 mount, photo 2026-10-29).
SADDLE_V = 22.9
CAP_V = 16.0                    # ... and of the cap's. The two set the smallest handle: 2 b > SADDLE_V + CAP_V
# b = apex-to-axis distance in a 90 deg V: (width + thickness) / 2 - bevel leg for an octagon, radius * sqrt 2
# for a round handle. 20-29 holds nearly every 3.9-4.7" grip shape; at 29 the thumbscrews still bite 8 mm.
HANDLE_B = (20.0, 29.0)
CAP_SCREW = (10.0, 1.5)         # printed M10 x 1.5 thumbscrews, one each side
CAP_SCREW_V = 32.0              # screw axis distance from the handle axis
PLATE_T = 6.0                   # mount plate under the rosette (knob seat = its underside)
# rise per mm of the pad's flare from the tooth ring up into the shell (1 = 45 deg; steeper prints just as well).
# Hand 2's pad stands 15 mm below its wrist: at 45 deg it spread as a skirt under the whole wrist, cut off by the
# shell's edge in walls up to 30 mm tall (63 cm3). At 85 deg it stays a round stem under the wrist (36 cm3). The
# evaluator's stands 11.5 mm below, since the forearm model deepens, and takes the stem too
PAD_SLOPE = 12.0

# strap tabs: (x of strap centre on the ulnar side, on the thumb side), strap width
STRAPS = {"forearm": (-62.0, -62.0), "hand": (47.0, 38.0)}
STRAP_W = 38.0                  # One-Wrap style hook-and-loop strap
# the hand strap runs from wing to wing under the shell, over the mount plate: room it keeps above the plate top at
# every rosette angle (the two cradles fitted by hand have 9.6 and 9.7; the generator's first build for hand 3,
# whose palm hangs 15 mm below its forearm, left 1.1)
STRAP_GAP = 9.0
TAB_TILT = 45.0                 # tabs rise outward like wings: print without support, strap runs straight through
TAB_T = 3.5                     # wing thickness
TAB_REACH = 13.5                # how far a wing stands out from the wall, in plan
TAB_ROUND = 6.0                 # its corners, and the fillets where it grows out of the wall (plan)
SLOT_W = 4.5                    # strap slot across the wing (its cut is vertical: wider in plan)
SLOT_FROM = 3.0                 # wall to slot, in plan

# fingertips hang into the tray: their pockets open out into funnels (no tight sockets to aim for)
FUNNEL_SLOPE = 1.7              # rise per mm around a pocket (~60 deg): lead-in, still carries the fingers
FUNNEL_FROM_X = 50.0            # funnels apply from here toward the fingertips (blended over 15 mm)
FUNNEL_ROUND = 2.5              # ball that rounds the funnel rims and the ridges between neighbouring cones
# the rim only trims the walls near the outline; further in, the liner follows the skin wherever it is
RIM_ZONE = 6.0                  # mm inside the hand's outline where the rim applies

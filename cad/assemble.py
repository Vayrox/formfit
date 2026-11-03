"""Put tray and mount together, check that nothing collides at any rosette angle, export for renders.

python assemble.py [angle ...]   (default 0; checks run over -45..45 in 15 deg steps)
"""
import json
import sys
import time

import numpy as np
import trimesh

import meshlib as M
import mount
import params as P
import tray


def load_tray():
    """Shell and liner as printed, the same in the frame the hand was built in (where the mount sits at P.PIVOT;
    differs only for a mirrored right hand), thread top and pad face."""
    s = tray.solids()
    return s["shell"], s["liner"], s["built"]["shell"], s["built"]["liner"], s["thread_top"], s["pad_face"]


def check(shell, liner, thread_top):
    rows = []
    ring = mount.cradle_ring()
    for ang in range(-45, 46, 15):
        a = mount.assembly(ang, thread_top=thread_top)
        for k in ("mount", "ring", "cap", "knob", "screws", "paddle"):
            v_s = (shell ^ a[k]).volume()
            v_l = (liner ^ a[k]).volume()
            v_r = (ring ^ a[k]).volume()
            # the rings bear flank on flank: their faceted flanks overlap by ~6 mm3 (0.005 mm deep)
            if v_s > 1.0 or v_l > 1.0 or v_r > (10.0 if k == "ring" else 1.0):
                rows.append((ang, k, round(v_s, 1), round(v_l, 1), round(v_r, 1)))
    return rows


if __name__ == "__main__":
    t0 = time.time()
    shell_out, liner_out, shell, liner, thread_top, pad_face = load_tray()
    print(f"tray built ({time.time()-t0:.0f} s), thread top {thread_top:.2f}, thread depth {thread_top - pad_face:.2f}")
    # only the crush ribs may reach into the seat wall (~0.3 mm3); anything more means the ring no longer fits
    print(f"cradle ring in its seat: {(shell ^ mount.cradle_ring()).volume():.2f} mm3 overlap (crush ribs)")
    rows = check(shell, liner, thread_top)
    print("collisions (angle, part, with shell / liner / cradle ring mm3):", rows or "none")
    angles = [float(a) for a in sys.argv[1:]] or [0.0]
    out = P.WORK / "asm"
    out.mkdir(exist_ok=True)
    M.export(shell_out, out / "shell.stl")
    M.export(liner_out, out / "liner.stl")
    M.export(mount.rosette_ring(), out / "ring.stl")               # print orientation, teeth up
    for k, (rib_h, rib_from) in enumerate(P.RING_TEST, 1):         # test rings, k notches each
        M.export(mount.rosette_ring(rib_h, rib_from, notches=k), out / f"ring_test{k}.stl")
    M.export(mount.cradle_ring(), out / "ring_cradle.stl")         # in place, for renders
    if P.MOUNT_SET:         # a cradle that takes another one's printed joint set (hand 2) gets no disc of its own
        M.export(tray.joint_test_disc(shell, thread_top, pad_face), out / "disc.stl")
    # heights make_3mf.py needs (support blocker in the seat and the thread)
    (out / "info.json").write_text(json.dumps({"thread_top": thread_top, "pad_face": pad_face}), encoding="utf-8")
    for ang in angles:
        a = mount.assembly(ang, thread_top=thread_top)
        for k, m in a.items():
            M.export(m, out / f"{k}_{int(ang)}.stl")          # print orientation source: never mirrored
            if P.MIRROR:
                # for renders next to the mirrored cradle only: the threads in these copies turn left-handed
                M.export(m.mirror((0, 1, 0)), out / f"{k}_{int(ang)}_view.stl")
    print(f"exported to {out} ({time.time()-t0:.0f} s)")

"""Bambu Studio project 3MF for PaddleUp: every part in print orientation, on plates, PETG + TPU 95A.

Filament slot 1 = PETG (Generic PETG), slot 2 = TPU 95A (Generic TPU, fed from the external spool).
Filament settings come from Bambu Studio's own system presets (inherits/include chains resolved here; found by
bambu_profiles, or set BAMBU_PROFILES to a profiles/BBL folder), printer and process settings from a P1S project
(templates/project_settings_p1s.json).
Geometry: the STLs that assemble.py writes to work/asm (assembly pose, rosette at 0 deg).

Usage: python make_3mf.py [each|test|ringtest|clamp] [pla]   -> out/paddleup.3mf
    each: one part per plate (out/paddleup_each.3mf), to measure every part with tools/slice_report.py
    test: joint test print without a hand (out/paddleup_test.3mf): disc with the shell's rosette + thread,
          knob, thumbscrews, mount, clamp cap
    ringtest: three rings with other crush ribs, 1-3 notches (out/paddleup_ringtest.3mf)
    clamp: the V-jaw clamp alone (out/paddleup_clamp.3mf): mount on one plate, cap + thumbscrews on the other
    pla:  Generic PLA instead of PETG for the hard parts (first test prints), file name gets _pla
"""
import functools
import json
import math
import os
import sys
import uuid
import zipfile
from pathlib import Path

import numpy as np
import trimesh

import params as P
from meshlib import check_closed

ASM = P.WORK / "asm"
TEMPLATES = Path(__file__).resolve().parent / "templates"
BED = 256.0
STRIDE = BED * 1.2          # Bambu Studio lays plates out on a grid with a 1/5 bed gap
# (system preset, colour, name on the plates)
FILAMENTS = [("Generic PETG", "#8DC63F", "PETG"), ("Generic TPU", "#2B2B2D", "TPU 95A")]


def rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


I3 = np.eye(3)
FLIP = rot("x", 180)
# the liner lies on its thumb-side rim, 50 deg over and the finger end 4 deg up: support then only touches the
# side that sits on the shell (7 g instead of 18 g of TPU support, 4 h instead of 6 h). A right hand's thumb is at +y.
LEAN = rot("y", -4) @ rot("x", -50 if P.MIRROR else 50)
# section test pieces stand on their wrist-side cut face
UPRIGHT = rot("y", -90)

MOUNT = {"wall_loops": "3", "sparse_infill_density": "20%", "sparse_infill_pattern": "gyroid"}
THREADED = {"wall_loops": "4", "sparse_infill_density": "25%"}       # printed threads want solid flanks
TPU = {"sparse_infill_pattern": "gyroid"}
TREE = {"enable_support": "1", "support_type": "tree(auto)"}
# TPU fuses to TPU support: two layers of air under the part (the tree support counts whole layers, 0.3 sliced the
# same as 0.2), one interface layer, branches further off the walls
TPU_SUPPORT = {"support_top_z_distance": "0.4", "support_interface_top_layers": "1", "support_object_xy_distance": "0.6"}
# PLA under a visible face: a stiffer interface that peels off as a sheet, three interlaced layers at ~58 % (0.3 mm
# between 0.42 lines, default 0.5); the gap stays one layer, two would sag the face
PLA_SUPPORT = {"support_interface_top_layers": "3", "support_interface_spacing": "0.3",
               "support_interface_pattern": "rectilinear_interlaced"}
SEAT = {"thick_bridges": "1"}       # round, stiffer strands for the ~40 mm ceiling of the ring seat
# name: (stl, filament slot, rotation, per-object settings)
PARTS = {
    "Cradle shell": ("shell.stl", 1, I3, {**TREE, **SEAT, **PLA_SUPPORT}),
    "Mount (upside down)": ("mount_0.stl", 1, FLIP, {**MOUNT, **SEAT}),
    "Clamp cap (split face down)": ("cap_0.stl", 1, FLIP, MOUNT),
    "Rosette knob": ("knob_0.stl", 1, I3, THREADED),
    "Thumbscrews": ("screws_0.stl", 1, I3, THREADED),
    "Liner": ("liner.stl", 2, LEAN, {**TPU, **TREE, **TPU_SUPPORT}),
    "Joint test disc": ("disc.stl", 1, I3, {**THREADED, **SEAT}),
    # the same ring twice: one goes into the shell's seat, one into the mount's
    "Rosette ring (cradle)": ("ring.stl", 1, I3, THREADED),
    "Rosette ring (mount)": ("ring.stl", 1, I3, THREADED),
    "Section shell": ("section_shell.stl", 1, UPRIGHT, {}),
    "Section liner": ("section_liner.stl", 2, UPRIGHT, TPU),
}
# rings with other crush ribs (P.RING_TEST), told apart by 1-3 notches in rim corners
RING_TESTS = [f"Ring test {k} ({k} notch{'es' if k > 1 else ''}, ribs {h:.2f})" for k, (h, _) in enumerate(P.RING_TEST, 1)]
PARTS.update({name: (f"ring_test{k}.stl", 1, I3, THREADED) for k, name in enumerate(RING_TESTS, 1)})
# plate names get " - <material>" from the slot of their first part
PLATES = [
    ("Cradle shell", [("Cradle shell", (128, 140))]),
    ("Mount, rings, cap, knob, screws", [("Mount (upside down)", (75, 195)), ("Clamp cap (split face down)", (180, 195)),
                                         ("Thumbscrews", (230, 195)), ("Rosette knob", (65, 95)),
                                         ("Rosette ring (cradle)", (130, 95)), ("Rosette ring (mount)", (185, 95))]),
    ("Liner", [("Liner", (128, 128))]),
]
# test print without a hand: the joint on a disc cut from the shell, the clamp; plates 1 + 2 fit two printers
TEST = [
    ("Joint test 1 (disc, rings, knob)", [("Joint test disc", (55, 128)), ("Rosette ring (cradle)", (125, 165)),
                                          ("Rosette ring (mount)", (125, 95)), ("Rosette knob", (195, 128))]),
    ("Joint test 2 (mount)", [("Mount (upside down)", (128, 128))]),
    ("Joint test 3 (clamp cap, thumbscrews)", [("Clamp cap (split face down)", (100, 128)), ("Thumbscrews", (180, 128))]),
    # the rings alone, for a reprint into a disc and mount that are already printed
    ("Joint test 4 (rings only)", [("Rosette ring (cradle)", (98, 128)), ("Rosette ring (mount)", (158, 128))]),
    # the parts whose holes changed, for a reprint next to plate 2: rings, knob and screws stay as printed
    ("Joint test 5 (disc, clamp cap)", [("Joint test disc", (60, 128)), ("Clamp cap (split face down)", (165, 128))]),
]
# the V-jaw clamp (2026-10-28) for the printed joint test: disc, rings and knob stay; mount and cap on one printer
# each. The v5 outer form (2026-10-29) kept the screws' seat and length, so the printed thumbscrews stay too:
# plate 3 only for a fresh set.
CLAMP = [("Clamp 1 (mount)", [("Mount (upside down)", (128, 128))]),
         ("Clamp 2 (cap)", [("Clamp cap (split face down)", (128, 128))]),
         ("Clamp 3 (thumbscrews, only if needed)", [("Thumbscrews", (128, 128))])]
# the test rings on one plate: each goes into the printed disc and mount, the firmest that still presses in wins
RINGTEST = [("Ring test (1-3 notches)", [(name, (80 + 48 * i, 128)) for i, name in enumerate(RING_TESTS)])]
# a 2 cm slice of the cradle (tray.py section x0 x1) before the whole one: one plate per printer
SECTION = [("Section test shell", [("Section shell", (128, 128))]),
           ("Section test liner", [("Section liner", (128, 128))])]
# Bambu Studio refuses plate and object names with characters that file names cannot have
BAD_CHARS = set('<>:/\\|?*"')
EXCLUDE = (0.0, 18.0, 0.0, 28.0)    # P1S bed_exclude_area (x0, x1, y0, y1)
GAP = 2.0                           # least room between parts and to the bed edge


# ---------------- filament presets ----------------
@functools.cache
def bambu_profiles():
    """Bambu Studio's system presets (a BBL folder) and their index (BBL.json beside it: name -> file). The copy in
    Bambu Studio's config folder comes first: the GUI loads that one (made on its first start, kept up to date
    online); then the one inside the installed app."""
    home = Path.home()
    tried = [Path(os.environ["BAMBU_PROFILES"])] if os.environ.get("BAMBU_PROFILES") else [
        Path(os.environ.get("APPDATA", home / "AppData" / "Roaming")) / "BambuStudio" / "system" / "BBL",   # Windows
        home / "Library" / "Application Support" / "BambuStudio" / "system" / "BBL",                           # macOS
        home / ".config" / "BambuStudio" / "system" / "BBL",                                                   # Linux
        Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "Bambu Studio" / "resources" / "profiles" / "BBL",
        Path("/Applications/BambuStudio.app/Contents/Resources/profiles/BBL"),
    ]
    for d in tried:
        if (d / "filament").is_dir() and (d / "process").is_dir():
            index = d.parent / "BBL.json"
            if not index.is_file():
                return d, {}
            lists = json.loads(index.read_text(encoding="utf-8"))
            return d, {e["name"]: e["sub_path"] for k in ("filament_list", "process_list") for e in lists.get(k, [])}
    sys.exit("Bambu Studio's system presets not found. Install Bambu Studio and start it once, or set BAMBU_PROFILES "
             "to a profiles/BBL folder. Looked in:\n  " + "\n  ".join(map(str, tried)))


def resolve(name, kind="filament"):
    """A system preset with its inherits/include chain merged in (child keys win)."""
    folder, index = bambu_profiles()
    d = json.loads((folder / index.get(name, f"{kind}/{name}.json")).read_text(encoding="utf-8"))
    out = {}
    if d.get("inherits"):
        out.update(resolve(d["inherits"], kind))
    for inc in d.get("include", []):
        out.update(resolve(inc, kind))
    out.update(d)
    return out


def slot_value(preset, key):
    v = preset[key]
    if not isinstance(v, list):
        return v
    variants = preset.get("filament_extruder_variant", ["Direct Drive Standard"])
    i = variants.index("Direct Drive Standard") if "Direct Drive Standard" in variants else 0
    return v[i] if i < len(v) else v[0]


def project_settings(n_plates):
    d = json.loads((TEMPLATES / "project_settings_p1s.json").read_text(encoding="utf-8"))
    n0 = len(d["filament_colour"])
    presets = [resolve(name) for name, _, _ in FILAMENTS]
    n = len(FILAMENTS)
    for k, v in list(d.items()):
        if isinstance(v, list) and len(v) == n0 and all(k in p for p in presets):
            d[k] = [slot_value(p, k) for p in presets]
    d["filament_settings_id"] = [name for name, _, _ in FILAMENTS]
    d["filament_ids"] = [p.get("filament_id", "") for p in presets]
    d["filament_colour"] = [c for _, c, _ in FILAMENTS]
    d["default_filament_colour"] = [""] * n
    d["filament_vendor"] = [slot_value(p, "filament_vendor") if "filament_vendor" in p else "Generic" for p in presets]
    # Bambu Studio 2.x keeps temperatures, flow ratio, max volumetric speed and retraction per extruder variant;
    # without this index every slot gets slot 1's values (the TPU plate printed at 255 C and 12 mm3/s)
    d["filament_self_index"] = [str(i + 1) for i in range(n)]
    d["filament_extruder_variant"] = ["Direct Drive Standard"] * n
    d["inherits_group"] = [""] * (n + 2)                 # system presets used as they are
    d["different_settings_to_system"] = [""] * (n + 2)
    d["flush_volumes_vector"] = ["140"] * (2 * n)
    d["flush_volumes_matrix"] = [("0" if i == j else "280") for i in range(n) for j in range(n)]
    d["wipe_tower_x"] = ["200"] * n_plates
    d["wipe_tower_y"] = ["20"] * n_plates
    d["enable_prime_tower"] = "0"
    # keys the template predates (travel accelerations) or holds stale: the GUI takes them from the system process
    # preset, the CLI from its built-in defaults (travel at 500 mm/s2 made every CLI time estimate too long)
    proc = resolve(d["print_settings_id"], "process")
    for k in ("travel_acceleration", "initial_layer_travel_acceleration", "overhang_totally_speed", "support_type",
              "tree_support_wall_count", "top_surface_pattern"):
        d[k] = slot_value(proc, k)
    return json.dumps(d, indent=4)


# ---------------- 3MF ----------------
def load(stl, src=None):
    m = trimesh.load_mesh((src or ASM) / stl, process=True)
    m.merge_vertices()
    check_closed(m, stl)
    return m


def extras(name, src=None):
    """Helper volumes that travel with a part, in the hand frame: (subtype, name, mesh)."""
    if name != "Cradle shell":
        return []
    info = json.loads(((src or ASM) / "info.json").read_text(encoding="utf-8"))
    # the ring seat and the blind M16 thread open downward: their ceilings get bridged, not filled with support
    z0, z1 = info["pad_face"] - 1.0, info["thread_top"] + 0.5
    r = P.SEAT_KEY / math.cos(math.pi / 12) + 1.0
    c = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=48)
    c.apply_translation((P.PIVOT[0], -P.PIVOT[1] if P.MIRROR else P.PIVOT[1], (z0 + z1) / 2))
    return [("support_blocker", "No support in the ring seat and thread", c)]


def mesh_xml(oid, m, uid):
    v = "\n".join(f'     <vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>' for x, y, z in m.vertices)
    t = "\n".join(f'     <triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces)
    return (f'  <object id="{oid}" p:UUID="{uid}" type="model">\n   <mesh>\n    <vertices>\n{v}\n    </vertices>\n'
            f'    <triangles>\n{t}\n    </triangles>\n   </mesh>\n  </object>\n')


def write(plates, out_path, src=None):
    cols = math.ceil(math.sqrt(len(plates)))
    model_objs, build_items, rels, settings_objs, plates_xml = [], [], [], [], []
    files = {}
    sub_id = 0
    for p_idx, (pname, objs) in enumerate(plates):
        bad = BAD_CHARS & set(pname + "".join(name for name, _ in objs))
        if bad:
            raise ValueError(f"Bambu Studio refuses names with {''.join(sorted(bad))}: {pname}")
        px = (p_idx % cols) * STRIDE
        py = -(p_idx // cols) * STRIDE
        instances, boxes = [], []
        for name, (cx, cy) in objs:
            stl, slot, R, cfg = PARTS[name]
            parts = [("normal_part", name, load(stl, src))] + extras(name, src)
            for _, _, q in parts:
                q.vertices = q.vertices @ R.T
            m = parts[0][2]
            mn, mx = m.vertices.min(axis=0), m.vertices.max(axis=0)
            off = np.array([(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, mn[2]])
            subs = []
            for subtype, part_name, q in parts:
                q.vertices = q.vertices - off
                sub_id += 1
                subs.append((sub_id, subtype, part_name, q))
            obj_id = 1000 + len(model_objs) + 1
            files[f"3D/Objects/object_{obj_id}.model"] = (
                '<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
                'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
                'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
                'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p">\n'
                ' <metadata name="BambuStudio:3mfVersion">1</metadata>\n <resources>\n'
                + "".join(mesh_xml(k, q, str(uuid.uuid4())) for k, _, _, q in subs)
                + ' </resources>\n <build/>\n</model>\n')
            rels.append(f' <Relationship Target="/3D/Objects/object_{obj_id}.model" Id="rel-{obj_id}" '
                        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>')
            comps = "".join(f'    <component p:path="/3D/Objects/object_{obj_id}.model" objectid="{k}" '
                            f'p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n' for k, _, _, _ in subs)
            model_objs.append(f'  <object id="{obj_id}" p:UUID="{uuid.uuid4()}" type="model">\n   <components>\n'
                              + comps + '   </components>\n  </object>')
            build_items.append(f'  <item objectid="{obj_id}" p:UUID="{uuid.uuid4()}" '
                               f'transform="1 0 0 0 1 0 0 0 1 {px + cx:.3f} {py + cy:.3f} 0" printable="1"/>')
            obj_cfg = "".join(f'    <metadata key="{key}" value="{val}"/>\n' for key, val in cfg.items())
            part_cfg = "".join(f'    <part id="{k}" subtype="{subtype}">\n'
                               f'      <metadata key="name" value="{part_name}"/>\n'
                               f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
                               f'      <metadata key="extruder" value="{slot}"/>\n    </part>\n'
                               for k, subtype, part_name, _ in subs)
            settings_objs.append(f'  <object id="{obj_id}">\n    <metadata key="name" value="{name}"/>\n'
                                 f'    <metadata key="extruder" value="{slot}"/>\n' + obj_cfg + part_cfg + '  </object>')
            instances.append(obj_id)
            size = mx - mn
            print(f"plate {p_idx + 1} {name:28s} {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:6.1f} mm, "
                  f"{m.volume / 1000:5.1f} cm3")
            box = (cx - size[0] / 2, cx + size[0] / 2, cy - size[1] / 2, cy + size[1] / 2)
            near = [o for o, b in boxes if min(box[1], b[1]) - max(box[0], b[0]) > -GAP
                    and min(box[3], b[3]) - max(box[2], b[2]) > -GAP]
            if (near or min(box[0], box[2]) < GAP or max(box[1], box[3]) > BED - GAP
                    or (box[0] < EXCLUDE[1] + GAP and box[2] < EXCLUDE[3] + GAP)):
                raise ValueError(f"plate {p_idx + 1}: {name} at {cx, cy} overlaps {near or 'the bed edge'}")
            boxes.append((name, box))
        inst_xml = "\n".join(f'    <model_instance>\n      <metadata key="object_id" value="{o}"/>\n'
                             f'      <metadata key="instance_id" value="0"/>\n'
                             f'      <metadata key="identify_id" value="{100 + o}"/>\n    </model_instance>'
                             for o in instances)
        plates_xml.append(f'  <plate>\n    <metadata key="plater_id" value="{p_idx + 1}"/>\n'
                          f'    <metadata key="plater_name" value="{pname} - {FILAMENTS[PARTS[objs[0][0]][1] - 1][2]}"/>\n'
                          f'    <metadata key="locked" value="false"/>\n{inst_xml}\n  </plate>')
    files["3D/3dmodel.model"] = (
        "<?xml version='1.0' encoding='UTF-8'?>\n<model xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" "
        "xmlns:p=\"http://schemas.microsoft.com/3dmanufacturing/production/2015/06\" unit=\"millimeter\" xml:lang=\"en-US\" "
        "requiredextensions=\"p\" xmlns:BambuStudio=\"http://schemas.bambulab.com/package/2021\">\n"
        " <metadata name=\"Application\">BambuStudio-02.04.00.70</metadata>\n"
        " <metadata name=\"BambuStudio:3mfVersion\">1</metadata>\n"
        " <metadata name=\"Title\">PaddleUp - scan-fitted pickleball paddle holder</metadata>\n"
        " <resources>\n" + "\n".join(model_objs) + "\n </resources>\n"
        f" <build p:UUID=\"{uuid.uuid4()}\">\n" + "\n".join(build_items) + "\n </build>\n</model>\n")
    files["Metadata/model_settings.config"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
                                               + "\n".join(settings_objs) + "\n" + "\n".join(plates_xml)
                                               + "\n</config>\n")
    files["Metadata/project_settings.config"] = project_settings(len(plates))
    files["3D/_rels/3dmodel.model.rels"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships '
                                            'xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                                            + "\n".join(rels) + "\n</Relationships>\n")
    files["_rels/.rels"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships '
                            'xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
                            ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" '
                            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n</Relationships>\n')
    files["[Content_Types].xml"] = ('<?xml version="1.0" encoding="UTF-8"?>\n<Types '
                                    'xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
                                    ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
                                    ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
                                    ' <Default Extension="png" ContentType="image/png"/>\n</Types>\n')
    out_path.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(out_path, "w", zipfile.ZIP_DEFLATED) as z:
        for name, text in files.items():
            z.writestr(name, text)
    print("wrote", out_path, f"{out_path.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    tag = ""
    if "pla" in sys.argv[1:]:
        FILAMENTS[0] = ("Generic PLA", FILAMENTS[0][1], "PLA")
        tag = "_pla"
    tag = P.TAG + tag
    if "section" in sys.argv[1:]:
        write(SECTION, P.OUT / f"paddleup_section{tag}.3mf")
    elif "each" in sys.argv[1:]:
        # test rings and section pieces have their own files (a section only exists after tray.py section)
        skip = set(RING_TESTS) | {name for _, objs in SECTION for name, _ in objs}
        write([(name, [(name, (128, 128))]) for name in PARTS if name not in skip], P.OUT / f"paddleup_each{tag}.3mf")
    elif "clamp" in sys.argv[1:]:
        write(CLAMP, P.OUT / f"paddleup_clamp{tag}.3mf")
    elif "ringtest" in sys.argv[1:]:
        write(RINGTEST, P.OUT / f"paddleup_ringtest{tag}.3mf")
    elif "test" in sys.argv[1:]:
        write(TEST, P.OUT / f"paddleup_test{tag}.3mf")
    elif not P.MOUNT_SET:
        # a cradle that takes another one's printed mount set (hand 2): shell and liner only
        write([PLATES[0], PLATES[2]], P.OUT / f"paddleup{tag}.3mf")
    else:
        write(PLATES, P.OUT / f"paddleup{tag}.3mf")

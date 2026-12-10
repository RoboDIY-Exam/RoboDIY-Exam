"""Scene module of the RoboDIY Exam task refit-keyed-control-box.

Refit the control box: take the lid off, lift the old mounting plate off the 4 standoff pins and put it into the red
scrap tray, put the new mounting plate onto the pins, plug the green terminal connector into its socket between the
power supply and the contactor, then close the enclosure with the lid again.

An industrial control-box assembly cell in a warehouse bay. An ESD workbench (aluminium profile frame, grey-green ESD
mat, the robot on a riser plate) carries a light-grey steel enclosure (260 x 380 x 100 mm, long axis along world y).
Inside it: 4 standoffs (20 mm) with 4 mm pins for a mounting plate, and a power supply and a contactor (95 mm tall)
with a 30 mm slot between them; at the slot bottom a green keyed socket (cavity 24.8 x 12.8 x 10 mm, a key rib on one of
its long walls: the side is hidden). The galvanised mounting plate (175 x 200 x 1.5 mm, 4 holes) carries a 60 x 25 mm
paper label at a hidden spot; the green terminal plug (24 x 12 x 22 mm) has a key groove down its local +y face; the
die-cast lid (1.6-1.9 kg) has a bar handle and a 15 mm locating skirt.
At the start the lid is seated on the enclosure, the old mounting plate (its own paper label at a hidden spot) sits
on the pins, and the new plate, the plug and a red scrap tray are on the bench, next to a marked lid rest area.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a
workpiece can touch is a real PhysX collider; the bay around the cell is visual only. No articulated mechanism: the
only declared non-contact mechanism is the platform's vacuum (a suction joint, attached only after the measured seal
check; the paper label is not sealable).
"""
import math

import numpy as np
from pxr import Gf, UsdGeom

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "refit-keyed-control-box"
TITLE = "Refit a control box"
GOAL = ("Refit the control box: take the lid off, lift the old mounting plate off the 4 standoff pins and put "
        "it into the red scrap tray, put the new mounting plate onto the pins, plug the green terminal "
        "connector into its socket between the power supply and the contactor, then close the enclosure with "
        "the lid again.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
REFIT = True                          # True: refit-keyed-control-box (lid seated, an old plate on the pins, a scrap tray)
SEED_BASE = 34000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · vacuum = declared attach after a measured seal check"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: the paper labels' spots on the two plates, which side of the socket has the key rib."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.55, -1.10, 1.50), (0.25, -0.05, 0.95), 28.0)
PIP_OFF = (0.30, -0.36, 0.20)
PIP_FOCAL = 45.0
PARTS = {"base_plate": ROOT + "/BasePlate", "terminal_plug": ROOT + "/Connector", "lid": ROOT + "/Lid"}
if REFIT:
    PARTS["old_plate"] = ROOT + "/OldPlate"
SEALABLE = {"base_plate": True, "terminal_plug": False, "lid": False, **({"old_plate": True} if REFIT else {})}
DECLARED_JOINTS = []
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
KEY = {"rib_w": 0.0020, "rib_protrusion": 0.0016, "rib_top_below_mouth": 0.0020, "groove_w": 0.0044, "groove_depth": 0.0019}
LABEL = [0.060, 0.025]                        # paper label (long side along the plate's local x)
TRAY = {"center_xy": [0.12, 0.43], "inner": [0.23, 0.26], "wall_h": 0.018, "floor_t": 0.004, "wall_t": 0.006}
REST_XY = [0.40, 0.43]                        # marked lid rest area on the bench (refit)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    enc_c = [0.50 + j(.015), 0.00 + j(.008)]
    pw, pd, pt = 0.175 + j(.004), 0.200 + j(.004), 0.0015 + j(.0003)
    comp_h = 0.095 - abs(j(.004))
    sock_x, cav_d = -0.010 + j(.02), 0.010 + j(.001)
    plate_xy, plate_yaw = [0.40 + j(.025), -0.36 + j(.02)], j(10.)
    plug_xy, plug_yaw = [0.20 + j(.025), -0.38 + j(.02)], j(25.)
    lid_mass = 1.6 + abs(j(.3)); lid_xy = [0.40 + j(.015), 0.43 + j(.01)]; lid_yaw = j(5.)
    mats = {"plate_mu": 0.4 + j(.05), "plug_mu": 0.5 + j(.05), "lid_mu": 0.6 + j(.08)}
    key_side = "+y" if rng.random() < 0.5 else "-y"                                   # hidden
    label_new = [float(rng.uniform(-0.03, 0.03)), float(rng.uniform(-0.045, 0.045))]  # hidden (plate-local)
    label_old = [float(rng.uniform(-0.02, 0.02)), float(rng.uniform(-0.04, 0.01))]    # hidden (refit: the old plate)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + 0.10,
        "enclosure": {"center_xy": r5(enc_c), "outer": [0.260, 0.380, 0.100], "wall": 0.004, "floor": 0.004, "yaw_deg": 0.0},
        "standoffs": {"local_xy": [[-0.072, -0.158], [0.072, -0.158], [-0.072, 0.012], [0.072, 0.012]],
                      "body_af": 0.010, "shoulder_h": 0.020, "pin_d": 0.004, "pin_h": 0.008},
        "plate": {"size": r5([pw, pd, pt]), "hole_d": 0.0065, "hole_local_xy": [[-0.072, -0.085], [0.072, -0.085], [-0.072, 0.085], [0.072, 0.085]],
                  "mass": round(7850 * pw * pd * pt, 4), "start_xy": r5(plate_xy), "start_yaw_deg": round(plate_yaw, 3),
                  "label": {"local_xy": r5(label_new), "size": LABEL, "collider": True, "sealable": False}},
        "components": {"psu_local": [[-0.105, 0.085], [0.060, 0.105]], "contactor_local": [[-0.105, 0.085], [0.135, 0.180]], "height": round(comp_h, 5)},
        "socket": {"local_xy": [round(sock_x, 5), 0.120], "body": [0.040, 0.028, 0.020], "cavity": [0.0248, 0.0128, round(cav_d, 5)], "chamfer": 0.0012,
                   "key": {"side": key_side, **{k: KEY[k] for k in ("rib_w", "rib_protrusion", "rib_top_below_mouth")}}},
        "connector": {"size": [0.024, 0.012, 0.022], "mass": 0.015, "start_xy": r5(plug_xy), "start_yaw_deg": round(plug_yaw, 3),
                      "key_groove": {"face": "+y", "w": KEY["groove_w"], "depth": KEY["groove_depth"]}},
        "lid": {"top": [0.266, 0.386, 0.004], "skirt_outer": [0.249, 0.369], "skirt_depth": 0.015, "skirt_t": 0.003,
                "handle": [0.022, 0.060, 0.026], "mass": round(lid_mass, 4), "start_xy": r5(lid_xy), "start_yaw_deg": round(lid_yaw, 3)},
        "materials": {k: round(v, 4) for k, v in mats.items()},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["plate.label.local_xy (the paper label's spot; not sealable)", "socket.key.side (which long wall has the key rib)"],
    }
    e = spec["enclosure"]; F = BT + e["floor"]; ex, ey = e["center_xy"]
    spec["derived"] = {
        "enclosure_floor_z": F,
        "pin_world_xy": [[round(ex + x, 5), round(ey + y, 5)] for x, y in spec["standoffs"]["local_xy"]],
        "plate_seated_center": [round(ex, 5), round(ey - 0.073, 5), round(F + spec["standoffs"]["shoulder_h"] + pt / 2, 6)],
        "socket_world_xy": [round(ex + spec["socket"]["local_xy"][0], 5), round(ey + spec["socket"]["local_xy"][1], 5)],
        "socket_mouth_z": F + spec["socket"]["body"][2],
        "socket_floor_z": round(F + spec["socket"]["body"][2] - spec["socket"]["cavity"][2], 6),
        "lid_seated_origin": [round(ex, 5), round(ey, 5), BT + e["outer"][2]],
    }
    if REFIT:
        sc = spec["derived"]["plate_seated_center"]
        spec["lid"].update(start_xy=[round(ex, 5), round(ey, 5)], start_yaw_deg=0.0, start_seated=True, rest_xy=list(REST_XY))
        spec["old_plate"] = {"size": spec["plate"]["size"], "hole_d": spec["plate"]["hole_d"], "hole_local_xy": spec["plate"]["hole_local_xy"],
                             "mass": spec["plate"]["mass"], "start_xyz": list(sc), "start_yaw_deg": 0.0,
                             "label": {"local_xy": r5(label_old), "size": LABEL, "collider": True, "sealable": False}}
        spec["scrap_tray"] = {**TRAY, "floor_z": BT + TRAY["floor_t"]}
        spec["hidden"].insert(1, "old_plate.label.local_xy (the old plate's label spot; not sealable)")
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
    P = "/World/Bay"; info = {"props": []}
    conc = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + "/Floor", (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, .001, 1.0)
    yellow = A.mat("AisleYellow", (.85, .62, .05), .6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, "BayWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.92, .95, .98))
    A.box(P + "/BackWall", (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, .002, 3.0)
    A.box(P + "/WallBand", (-1.795, 0.0, 1.10), (0.012, 8.0, 0.10), A.mat("WallBand", (.10, .32, .55), .5), .001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    # parts rack with small enclosures and DIN-rail boxes (visual)
    rack = A.mat("RackBlue", (.10, .24, .46), .45, .3); grey = A.mat("BoxGrey", (.62, .64, .61), .5)
    rx, ry = 1.30, 0.95
    A.box(P + "/Rack/Frame", (rx, ry, 0.70), (0.50, 1.10, 1.40), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (rx - 0.01, ry, 0.30 + 0.42 * k), (0.48, 1.06, 0.02), grey, .002)
        for m in range(3):
            A.box(P + f"/Rack/Box{k}_{m}", (rx - 0.02, ry - 0.34 + 0.34 * m, 0.40 + 0.42 * k), (0.30, 0.22, 0.17), grey, .003)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Aluminium-profile ESD workbench (1.26 x 1.24 m) with a grey-green ESD mat; the robot on a riser plate; a back upright
    with an LED bar and a work-instruction monitor."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9)
    mat_esd = A.mat("ESDMat", (.085, .13, .125), .9)
    mdf = A.mat("WorktopEdge", (.16, .16, .17), .6)
    dark = A.mat("DarkPlastic", (.03, .03, .035), .55)
    x0, x1, y0, y1 = -0.34, 0.92, -0.52, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Worktop", (cx, cy, BT - 0.017), (W, D, 0.03), mdf, .003)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), mat_esd, .0008, .5)
    A.collider_box(P + "/WorktopCollider", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2 + 0.03), (0.045, 0.045, BT - 0.062), alu, .004)
            A.prism(nm("Foot_", x, y), (x, y, 0.015), 0.03, 0.03, dark, 20)
    for y in [y0 + .03, y1 - .03]:
        A.box(nm("RailX_", y), (cx, y, 0.18), (W - 0.06, 0.045, 0.045), alu, .004)
        A.box(nm("TopRailX_", y), (cx, y, BT - 0.055), (W - 0.06, 0.045, 0.045), alu, .004)
    for x in [x0 + .03, x1 - .03]:
        A.box(nm("RailY_", x), (x, cy, 0.18), (0.045, D - 0.06, 0.045), alu, .004)
    A.box(P + "/LowerShelf", (cx, cy, 0.215), (W - 0.1, D - 0.1, 0.018), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    for y in [y0 + .06, y1 - .06]:
        A.box(nm("Upright_", y), (x0 + 0.02, y, BT + 0.62), (0.045, 0.045, 1.24), alu, .004)
    A.box(P + "/UprightTop", (x0 + 0.02, cy, BT + 1.24), (0.045, D - 0.08, 0.045), alu, .004)
    A.box(P + "/LEDBar", (x0 + 0.05, cy, BT + 1.20), (0.06, D - 0.2, 0.03), A.mat("LEDHousing", (.75, .76, .77), .4, .5), .003)
    A.box(P + "/LEDDiffuser", (x0 + 0.05, cy, BT + 1.184), (0.045, D - 0.22, 0.004), A.mat("LEDDiffuser", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.2)), .001)
    # work-instruction monitor (visual): dark screen with three step rows
    M = ROOT + "/Monitor"; mx, my, mz = -0.30, 0.50, BT + 0.62
    A.box(M + "/Arm", (mx, my, mz - 0.18), (0.03, 0.03, 0.36), alu, .003)
    A.box(M + "/Housing", (mx + 0.03, my, mz), (0.03, 0.54, 0.32), A.mat("MonitorBlack", (.02, .02, .022), .45), .006)
    A.box(M + "/Screen", (mx + 0.0455, my, mz), (0.001, 0.51, 0.29), A.mat("ScreenBg", (.03, .05, .08), .3, 0, emissive=(.05, .09, .16)), .0002)
    for k, col in enumerate([(.3, 2.2, .5), (.3, 1.0, 2.4), (2.4, 1.9, .5)]):
        A.box(M + f"/Row{k}", (mx + 0.0465, my + 0.06, mz + 0.09 - 0.09 * k), (0.001, 0.30, 0.035), A.mat(f"ScreenRow{k}", (.1, .1, .1), .3, 0, emissive=(col[0] * .4, col[1] * .4, col[2] * .4)), .0002)
        A.box(M + f"/Dot{k}", (mx + 0.0465, my - 0.17, mz + 0.09 - 0.09 * k), (0.001, 0.05, 0.05), A.mat(f"ScreenDot{k}", (.1, .1, .1), .3, 0, emissive=col), .0002)
    return {"worktop_z": BT, "bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _plate_mesh(A, path, W, D, T, holes, r, mat, n=20):
    """Plate visual with real round holes: band quads + square-to-circle rings around each hole."""
    pts, faces = [], []

    def P(x, y, z):
        pts.append([x, y, z]); return len(pts) - 1
    hs = 0.008
    xs = sorted(set([-W / 2, W / 2] + [hx - hs for hx, _ in holes] + [hx + hs for hx, _ in holes]))
    ys = sorted(set([-D / 2, D / 2] + [hy - hs for _, hy in holes] + [hy + hs for _, hy in holes]))

    def in_hole_cell(xa, xb, ya, yb):
        for hx, hy in holes:
            if abs((xa + xb) / 2 - hx) < 1e-9 + hs / 2 and abs((ya + yb) / 2 - hy) < hs / 2 + 1e-9:
                return (hx, hy)
        return None

    def sq(hx, hy, a):
        c, s = math.cos(a), math.sin(a); t = hs / max(abs(c), abs(s)); return hx + t * c, hy + t * s
    for z, flip in [(T / 2, False), (-T / 2, True)]:
        for i in range(len(xs) - 1):
            for k in range(len(ys) - 1):
                xa, xb, ya, yb = xs[i], xs[i + 1], ys[k], ys[k + 1]
                h = in_hole_cell(xa, xb, ya, yb)
                if h is None:
                    f = [P(xa, ya, z), P(xb, ya, z), P(xb, yb, z), P(xa, yb, z)]
                    faces.append(f[::-1] if flip else f)
                else:
                    hx, hy = h
                    for m in range(n):
                        a0, a1 = 2 * math.pi * m / n, 2 * math.pi * (m + 1) / n
                        o0, o1 = sq(hx, hy, a0), sq(hx, hy, a1)
                        f = [P(hx + r * math.cos(a0), hy + r * math.sin(a0), z), P(*o0, z), P(*o1, z), P(hx + r * math.cos(a1), hy + r * math.sin(a1), z)]
                        faces.append(f[::-1] if not flip else f)
    c = [(-W / 2, -D / 2), (W / 2, -D / 2), (W / 2, D / 2), (-W / 2, D / 2)]
    for m in range(4):
        (xa, ya), (xb, yb) = c[m], c[(m + 1) % 4]
        faces.append([P(xa, ya, -T / 2), P(xb, yb, -T / 2), P(xb, yb, T / 2), P(xa, ya, T / 2)])
    for hx, hy in holes:
        for m in range(n):
            a0, a1 = 2 * math.pi * m / n, 2 * math.pi * (m + 1) / n
            faces.append([P(hx + r * math.cos(a1), hy + r * math.sin(a1), -T / 2), P(hx + r * math.cos(a0), hy + r * math.sin(a0), -T / 2),
                          P(hx + r * math.cos(a0), hy + r * math.sin(a0), T / 2), P(hx + r * math.cos(a1), hy + r * math.sin(a1), T / 2)])
    return A.mesh(path, pts, faces, mat, 0.12)


def _make_plate(A, spec, PP, pl, xyz, yaw, zinc, label_mat):
    """A galvanised mounting plate: 4 holes (octagonal hole cells: a 4 mm pin sits at most 1.0-1.25 mm off-centre), the
    paper label as a real 0.3 mm collider named LabelCol (the platform's seal check fails on it)."""
    pw, pd, pt = pl["size"]
    S.rigid(A, PP, xyz, yaw, pl["mass"])
    _plate_mesh(A, PP + "/Visual", pw, pd, pt, pl["hole_local_xy"], pl["hole_d"] / 2, zinc)
    lb = pl["label"]
    A.box(PP + "/PartLabel", (lb["local_xy"][0], lb["local_xy"][1], pt / 2 + 0.00015), (lb["size"][0], lb["size"][1], 0.0003), label_mat, .0001)
    mu = spec["materials"]["plate_mu"]
    pm_pl = A.pmat("plate_steel", mu, mu - .05)
    r_h = pl["hole_d"] / 2; hs = 0.008
    hx_, hy_ = abs(pl["hole_local_xy"][0][0]), abs(pl["hole_local_xy"][0][1])
    ybands = [(-pd / 2, -hy_ - hs, False), (-hy_ - hs, -hy_ + hs, True), (-hy_ + hs, hy_ - hs, False), (hy_ - hs, hy_ + hs, True), (hy_ + hs, pd / 2, False)]
    k = 0

    def sq(a):
        c, s_ = math.cos(a), math.sin(a); t = hs / max(abs(c), abs(s_)); return (t * c, t * s_)
    for ya, yb, cells in ybands:
        if not cells:
            A.collider_box(PP + f"/Col{k}", (0, (ya + yb) / 2, 0), (pw, yb - ya, pt), pm_pl, .0005); k += 1
            continue
        for xa, xb in [(-pw / 2, -hx_ - hs), (-hx_ + hs, hx_ - hs), (hx_ + hs, pw / 2)]:
            A.collider_box(PP + f"/Col{k}", ((xa + xb) / 2, (ya + yb) / 2, 0), (xb - xa, yb - ya, pt), pm_pl, .0005); k += 1
        cy0 = (ya + yb) / 2
        for cx0 in (-hx_, hx_):
            angs = [math.radians(22.5 + 45 * m) for m in range(8)]
            for m in range(8):
                a0, a1 = angs[m], angs[(m + 1) % 8] + (2 * math.pi if m == 7 else 0)
                poly = [(r_h * math.cos(a0), r_h * math.sin(a0)), sq(a0)]
                corner = None
                for cang in [math.radians(45 + 90 * q) for q in range(5)]:
                    if a0 < cang < a1:
                        corner = (hs * math.copysign(1, math.cos(cang)), hs * math.copysign(1, math.sin(cang)))
                if corner:
                    poly.append(corner)
                poly += [sq(a1), (r_h * math.cos(a1), r_h * math.sin(a1))]
                pts = [[cx0 + x, cy0 + y, z] for x, y in poly for z in (-pt / 2, pt / 2)]
                h = A.hull(PP + f"/HoleCell{k}_{m}", pts, None)
                A.make_collider(h, pm_pl, .0005); UsdGeom.Imageable(h).MakeInvisible()
            k += 1
    A.collider_box(PP + "/LabelCol", (lb["local_xy"][0], lb["local_xy"][1], pt / 2 + 0.00015), (lb["size"][0], lb["size"][1], 0.0003), pm_pl, .0003)


def add_task(A, spec):
    st = A.stage; out = {}
    e = spec["enclosure"]; ex, ey = e["center_xy"]; L, Wd, H = e["outer"]
    w = e["wall"]; F = BT + e["floor"]
    ral7035 = A.mat("EnclosureCoat", (.62, .64, .61), .48, 0.)
    gasket = A.mat("Gasket", (.02, .02, .022), .8)
    zinc = A.texmat("GalvSteel", "ambientCG/Metal009_2K-JPG", "Metal009_2K-JPG", color=(1.05, 1.07, 1.1), uv=(3, 3))
    brass = A.mat("Brass", (.62, .48, .22), .3, 1.)
    psu_m = A.mat("PSUAlu", (.55, .57, .6), .35, .85)
    gray_pl = A.mat("ContactorGray", (.36, .37, .38), .55)
    green = A.mat("TerminalGreen", (.08, .38, .16), .45)
    black = A.mat("HandleBlack", (.03, .03, .033), .4)
    label = A.mat("LabelWhite", (.85, .85, .82), .6)
    led = A.mat("LEDGreen", (.1, .9, .2), .3, 0, emissive=(0.2, 3.0, 0.4))
    pm_enc = A.pmat("enclosure", .4, .35)
    PE = ROOT + "/Enclosure"
    A.xform(PE)
    walls = {
        "Floor": ((ex, ey, BT + e["floor"] / 2), (L, Wd, e["floor"])),
        "WallXn": ((ex - L / 2 + w / 2, ey, BT + H / 2), (w, Wd, H)),
        "WallXp": ((ex + L / 2 - w / 2, ey, BT + H / 2), (w, Wd, H)),
        "WallYn": ((ex, ey - Wd / 2 + w / 2, BT + H / 2), (L - 2 * w, w, H)),
        "WallYp": ((ex, ey + Wd / 2 - w / 2, BT + H / 2), (L - 2 * w, w, H)),
    }
    for n, (c, sz) in walls.items():
        A.box(PE + "/" + n, c, sz, ral7035, .0015, .3)
        A.collider_box(PE + "/" + n + "_col", c, sz, pm_enc)
    for sx in [-1, 1]:
        for sy in [-1, 1]:
            A.box(PE + f"/Foot_{sx}_{sy}", (ex + sx * (L / 2 + 0.008), ey + sy * (Wd / 2 - 0.02), BT + 0.002), (0.016, 0.03, 0.004), ral7035, .001)
    A.box(PE + "/GlandPlate", (ex + L / 2 + 0.0005, ey + 0.10, BT + 0.035), (0.001, 0.10, 0.04), gasket, .0003)
    for k in range(3):
        A.prism(PE + f"/Gland{k}", (ex + L / 2 + 0.006, ey + 0.07 + k * 0.03, BT + 0.035), 0.007, 0.012, black, 16, axis="X")
    A.box(PE + "/RatingLabel", (ex - L / 2 + w + 0.0006, ey + 0.12, BT + 0.07), (0.001, 0.05, 0.025), label, .0002)
    so = spec["standoffs"]
    for i, (lx, ly) in enumerate(so["local_xy"]):
        x, y = ex + lx, ey + ly
        A.prism(PE + f"/Standoff{i}/Hex", (x, y, F + so["shoulder_h"] / 2), so["body_af"] / math.sqrt(3), so["shoulder_h"], zinc, 6)
        A.prism(PE + f"/Standoff{i}/Pin", (x, y, F + so["shoulder_h"] + (so["pin_h"] - 0.001) / 2), so["pin_d"] / 2, so["pin_h"] - 0.001, zinc, 20)
        A.prism(PE + f"/Standoff{i}/Chamfer", (x, y, F + so["shoulder_h"] + so["pin_h"] - 0.0005), so["pin_d"] / 2, 0.001, zinc, 20, r_top=so["pin_d"] / 2 - 0.0008)
        c1 = UsdGeom.Cylinder.Define(st, PE + f"/Standoff{i}/BodyCol"); c1.CreateRadiusAttr(so["body_af"] / 2); c1.CreateHeightAttr(so["shoulder_h"])
        UsdGeom.XformCommonAPI(c1).SetTranslate(Gf.Vec3d(x, y, F + so["shoulder_h"] / 2)); A.make_collider(c1.GetPrim(), pm_enc); UsdGeom.Imageable(c1).MakeInvisible()
        c2 = UsdGeom.Cylinder.Define(st, PE + f"/Standoff{i}/PinCol"); c2.CreateRadiusAttr(so["pin_d"] / 2); c2.CreateHeightAttr(so["pin_h"])
        UsdGeom.XformCommonAPI(c2).SetTranslate(Gf.Vec3d(x, y, F + so["shoulder_h"] + so["pin_h"] / 2)); A.make_collider(c2.GetPrim(), pm_enc); UsdGeom.Imageable(c2).MakeInvisible()
    comp = spec["components"]; Hc = comp["height"]
    for name, ((lx0, lx1), (ly0, ly1)), m in [("PSU", comp["psu_local"], psu_m), ("Contactor", comp["contactor_local"], gray_pl)]:
        c = (ex + (lx0 + lx1) / 2, ey + (ly0 + ly1) / 2, F + Hc / 2); sz = (lx1 - lx0, ly1 - ly0, Hc)
        A.box(PE + f"/{name}/Body", c, sz, m, .003)
        A.collider_box(PE + f"/{name}/Col", c, sz, pm_enc)
        for k in range(5):
            xx = ex + lx0 + 0.02 + k * (lx1 - lx0 - 0.04) / 4
            A.prism(PE + f"/{name}/Screw{k}", (xx, c[1], F + Hc + 0.001), 0.003, 0.002, zinc, 12)
        A.box(PE + f"/{name}/Label", (c[0] + 0.02, ey + ly0 - 0.0006, F + Hc * 0.62), (0.05, 0.001, 0.028), label, .0002)
        if name == "PSU":
            A.box(PE + f"/{name}/LED", (c[0] - 0.03, ey + ly0 - 0.0008, F + Hc * 0.85), (0.004, 0.0015, 0.003), led, .0005)
            for k in range(8):
                A.box(PE + f"/{name}/Vent{k}", (ex + lx0 + 0.03 + k * 0.016, c[1], F + Hc + 0.0003), (0.008, (ly1 - ly0) * 0.6, 0.0008), black, .0002)
    # recessed keyed socket (static): base + 4 chamfered walls + the key rib on one long wall
    so_ = spec["socket"]; sx_, sy_ = ex + so_["local_xy"][0], ey + so_["local_xy"][1]
    bx, by, bz = so_["body"]; cx_, cy_, cz_ = so_["cavity"]
    PS = PE + "/Socket"
    sock = {
        "Base": ((sx_, sy_, F + (bz - cz_) / 2), (bx, by, bz - cz_)),
        "WallXn": ((sx_ - (cx_ / 2 + (bx - cx_) / 4), sy_, F + bz - cz_ / 2), ((bx - cx_) / 2, by, cz_)),
        "WallXp": ((sx_ + (cx_ / 2 + (bx - cx_) / 4), sy_, F + bz - cz_ / 2), ((bx - cx_) / 2, by, cz_)),
        "WallYn": ((sx_, sy_ - (cy_ / 2 + (by - cy_) / 4), F + bz - cz_ / 2), (cx_, (by - cy_) / 2, cz_)),
        "WallYp": ((sx_, sy_ + (cy_ / 2 + (by - cy_) / 4), F + bz - cz_ / 2), (cx_, (by - cy_) / 2, cz_)),
    }
    ch = so_["chamfer"]
    for n, (c, sz) in sock.items():
        lo = np.asarray(c) - np.asarray(sz) / 2; hi = np.asarray(c) + np.asarray(sz) / 2
        if n == "Base":
            A.box(PS + "/" + n, c, sz, green, .0006)
            A.collider_box(PS + "/" + n + "_col", c, sz, pm_enc, .0005)
            continue
        axis = 0 if n.startswith("WallX") else 1; sign = 1 if n.endswith("n") else -1
        wb = A.chamfered_bar(PS + "/" + n, lo, hi, axis, sign, ch, True, green)
        A.make_collider(wb, pm_enc, .0005)
    kk = so_["key"]; sg = 1.0 if kk["side"] == "+y" else -1.0
    rz0, rz1 = F + bz - cz_, F + bz - kk["rib_top_below_mouth"]
    rc = (sx_, sy_ + sg * (cy_ / 2 - kk["rib_protrusion"] / 2), (rz0 + rz1) / 2); rs = (kk["rib_w"], kk["rib_protrusion"], rz1 - rz0)
    A.box(PS + "/KeyRib", rc, rs, green, .0002)
    A.collider_box(PS + "/KeyRib_col", rc, rs, pm_enc, .0003)
    for k in range(4):
        A.prism(PS + f"/ContactPin{k}", (sx_ - 0.009 + k * 0.006, sy_, F + bz - cz_ + 0.003), 0.0008, 0.006, brass, 8)
    A.box(PS + "/Marking", (sx_, sy_ - by / 2 - 0.0004, F + bz * 0.5), (0.016, 0.0006, 0.006), label, .0001)
    out["socket_center"] = [sx_, sy_]
    # mounting plate(s)
    pl = spec["plate"]; pt = pl["size"][2]
    _make_plate(A, spec, ROOT + "/BasePlate", pl, (pl["start_xy"][0], pl["start_xy"][1], BT + pt / 2), pl["start_yaw_deg"], zinc, label)
    out["plate_path"] = ROOT + "/BasePlate"
    if REFIT:
        op = spec["old_plate"]
        _make_plate(A, spec, ROOT + "/OldPlate", op, tuple(op["start_xyz"]), op["start_yaw_deg"], zinc, label)
        out["old_plate_path"] = ROOT + "/OldPlate"
        tr = spec["scrap_tray"]; tx, ty = tr["center_xy"]; ix, iy = tr["inner"]; wt, wh, ft = tr["wall_t"], tr["wall_h"], tr["floor_t"]
        PT_ = ROOT + "/ScrapTray"; red = A.mat("TrayRed", (.62, .10, .07), .5, .1); pm_tr = A.pmat("tray", .5, .45)
        parts_ = {"Floor": ((tx, ty, BT + ft / 2), (ix + 2 * wt, iy + 2 * wt, ft)),
                  "WallXn": ((tx - ix / 2 - wt / 2, ty, BT + wh / 2), (wt, iy + 2 * wt, wh)), "WallXp": ((tx + ix / 2 + wt / 2, ty, BT + wh / 2), (wt, iy + 2 * wt, wh)),
                  "WallYn": ((tx, ty - iy / 2 - wt / 2, BT + wh / 2), (ix, wt, wh)), "WallYp": ((tx, ty + iy / 2 + wt / 2, BT + wh / 2), (ix, wt, wh))}
        for n_, (c_, sz_) in parts_.items():
            A.box(PT_ + "/" + n_, c_, sz_, red, .0015)
            A.collider_box(PT_ + "/" + n_ + "_col", c_, sz_, pm_tr)
        A.box(PT_ + "/Tag", (tx, ty - iy / 2 - wt - 0.0004, BT + wh * 0.55), (0.06, 0.0008, 0.010), A.mat("TagWhite", (.9, .9, .88), .6), .0002)
        out["scrap_tray_path"] = PT_
        # lid rest area: yellow floor-tape outline on the mat (visual only)
        tape = A.mat("RestTape", (.90, .70, .05), .6); rx, ry = REST_XY; hx, hy = 0.155, 0.215
        for n_, c_, sz_ in [("N", (rx, ry + hy, BT + 0.0003), (2 * hx + 0.02, 0.02, 0.0006)), ("S", (rx, ry - hy, BT + 0.0003), (2 * hx + 0.02, 0.02, 0.0006)),
                            ("E", (rx + hx, ry, BT + 0.0003), (0.02, 2 * hy, 0.0006)), ("W", (rx - hx, ry, BT + 0.0003), (0.02, 2 * hy, 0.0006))]:
            A.box(ROOT + f"/RestArea/Tape{n_}", c_, sz_, tape, .0001)
    # terminal plug with a key groove down its local +y face and a ribbed grip top
    cn = spec["connector"]; cxs, cys, czs = cn["size"]
    PC = ROOT + "/Connector"
    S.rigid(A, PC, (cn["start_xy"][0], cn["start_xy"][1], BT + czs / 2), cn["start_yaw_deg"], cn["mass"])
    mu = spec["materials"]
    pm_pa = A.pmat("connector_pa", mu["plug_mu"], mu["plug_mu"] - .05)
    rib_h = 0.0012; lead = 0.002
    kg = cn["key_groove"]; gw, gd = kg["w"], kg["depth"]; xw = (cxs - gw) / 2
    for nm_, cx0, sx0, sy0, cy0 in (("L", -(gw + xw) / 2, xw, cys, 0.0), ("R", (gw + xw) / 2, xw, cys, 0.0), ("M", 0.0, gw, cys - gd, -gd / 2)):
        A.box(PC + f"/Body{nm_}", (cx0, cy0, -rib_h / 2), (sx0, sy0, czs - rib_h), green, 0.0)
        A.collider_box(PC + f"/BodyCol{nm_}", (cx0, cy0, (lead - rib_h) / 2), (sx0, sy0, czs - rib_h - lead), pm_pa, .0005)
    nx = (cxs - 0.002 - gw) / 2
    for nm_, cx0, sx0, sy0, cy0 in (("L", -(gw + nx) / 2, nx, cys - 0.002, 0.0), ("R", (gw + nx) / 2, nx, cys - 0.002, 0.0),
                                    ("M", 0.0, gw, cys - 0.002 - max(gd - 0.001, 0.0), -max(gd - 0.001, 0.0) / 2)):
        A.collider_box(PC + f"/NoseCol{nm_}", (cx0, cy0, -czs / 2 + lead / 2), (sx0, sy0, lead), pm_pa, .0005)
    for r in range(6):
        xr = -cxs / 2 + 0.002 + r * (cxs - 0.004) / 5
        A.box(PC + f"/Rib{r}", (xr, 0, czs / 2 - rib_h / 2), (0.0012, cys - 0.001, rib_h), green, .0003)
        A.collider_box(PC + f"/RibCol{r}", (xr, 0, czs / 2 - rib_h / 2), (0.0012, cys - 0.001, rib_h), pm_pa, .0003)
    for r in range(3):
        xr = -0.008 + r * 0.008
        A.prism(PC + f"/Screw{r}", (xr, -cys / 2 - 0.0003, 0.004), 0.0018, 0.0008, zinc, 12, axis="Y")
        A.box(PC + f"/WireEntry{r}", (xr, cys / 2 + 0.0002, -0.001), (0.0035, 0.0006, 0.0035), black, .0002)
    out["connector_path"] = PC
    # finned die-cast lid with a bar handle and a locating skirt
    ld = spec["lid"]; lx, ly, lt = ld["top"]; sxo, syo = ld["skirt_outer"]; sd = ld["skirt_depth"]; stt = ld["skirt_t"]
    PL = ROOT + "/Lid"
    S.rigid(A, PL, (ld["start_xy"][0], ld["start_xy"][1], (BT + H) if ld.get("start_seated") else (BT + sd)), ld["start_yaw_deg"], ld["mass"])
    pm_lid = A.pmat("lid_coat", mu["lid_mu"], mu["lid_mu"] - .1)
    A.box(PL + "/Top", (0, 0, lt / 2), (lx, ly, lt), ral7035, .0015, .3)
    A.collider_box(PL + "/TopCol", (0, 0, lt / 2), (lx, ly, lt), pm_lid)
    A.box(PL + "/Gasket", (0, 0, -0.0008), (lx - 0.012, ly - 0.012, 0.0016), gasket, .0004)
    sk = {"SkXn": ((-sxo / 2 + stt / 2, 0, -sd / 2), (stt, syo, sd)), "SkXp": ((sxo / 2 - stt / 2, 0, -sd / 2), (stt, syo, sd)),
          "SkYn": ((0, -syo / 2 + stt / 2, -sd / 2), (sxo - 2 * stt, stt, sd)), "SkYp": ((0, syo / 2 - stt / 2, -sd / 2), (sxo - 2 * stt, stt, sd))}
    for n, (c, sz) in sk.items():
        lo = np.asarray(c) - np.asarray(sz) / 2; hi = np.asarray(c) + np.asarray(sz) / 2
        axis = 0 if n.startswith("SkX") else 1; sign = -1 if n.endswith("n") else 1
        wb = A.chamfered_bar(PL + "/" + n, lo, hi, axis, sign, 0.0025, False, ral7035)
        A.make_collider(wb, pm_lid, .001)
    fin_h = 0.008

    def tag(v, f):
        return f"{v:+.{f}f}".replace(".", "p").replace("+", "P").replace("-", "M")
    for fx in [-0.115, -0.095, -0.075, 0.075, 0.095, 0.115]:
        A.box(PL + "/Fin" + tag(fx, 3), (fx, 0, lt + fin_h / 2), (0.0025, ly - 0.03, fin_h), ral7035, .0008, .3)
        A.collider_box(PL + "/FinCol" + tag(fx, 3), (fx, 0, lt + fin_h / 2), (0.0025, ly - 0.03, fin_h), pm_lid, .0005)
    for fy in [-0.16, -0.12, -0.08, 0.08, 0.12, 0.16]:
        A.box(PL + "/CrossFin" + tag(fy, 2), (0, fy, lt + fin_h / 2), (0.13, 0.0025, fin_h), ral7035, .0008, .3)
        A.collider_box(PL + "/CrossFinCol" + tag(fy, 2), (0, fy, lt + fin_h / 2), (0.13, 0.0025, fin_h), pm_lid, .0005)
    hx, hy, hz = ld["handle"]
    A.box(PL + "/Handle", (0, 0, lt + hz / 2), (hx, hy, hz), black, .004)
    A.collider_box(PL + "/HandleCol", (0, 0, lt + hz / 2), (hx, hy, hz), A.pmat("handle", .6, .5))
    for sy in [-1, 1]:
        A.prism(PL + f"/HandleScrew{sy}", (0, sy * (hy / 2 - 0.008), lt + hz + 0.0004), 0.003, 0.0008, zinc, 12)
    out["lid_path"] = PL
    return out


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# -------------------------------------------------------------------------------------------- names, state, observing
def name_of(p):
    if "/Enclosure/Standoff" in p: return "standoff"
    if "/Enclosure/PSU" in p: return "psu"
    if "/Enclosure/Contactor" in p: return "contactor"
    if "/Enclosure/Socket" in p: return "socket"
    if "/Enclosure" in p: return "enclosure"
    if "/ScrapTray" in p: return "scrap_tray"
    if "/Bench/" in p: return "bench_mat"
    return None


def extra_state(env):
    return {}


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _plug_depth_mm(env):
    sp = env.spec; c = env.part_state("terminal_plug")["pos"]
    return 1000 * (sp["derived"]["socket_mouth_z"] - (c[2] - sp["connector"]["size"][2] / 2))


def hud(env):
    try:
        return f"Measured: plug bottom {_plug_depth_mm(env):.1f} mm below the socket mouth (seated: >= 8 mm)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; d = sp["derived"]
    objs = {}
    for k in PARTS:
        st = env.part_state(k)
        objs[k] = {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist()}
    objs["base_plate"]["bbox_m"] = [round(x, 5) for x in sp["plate"]["size"]]
    objs["base_plate"]["label"] = "60 x 25 mm paper label on the top face (long side along the plate's local x), not sealable; its position is not reported"
    objs["base_plate"]["holes"] = {"local_xy": sp["plate"]["hole_local_xy"], "diameter_m": sp["plate"]["hole_d"]}
    objs["terminal_plug"]["bbox_m"] = list(sp["connector"]["size"])
    objs["terminal_plug"]["key_groove"] = "4.4 mm wide x 1.9 mm deep groove down the full height of the plug's local +y face"
    objs["lid"]["bbox_m"] = [0.266, 0.386, 0.034]
    objs["lid"]["note"] = "pos = the lid's origin: the underside of its top plate (seated: at the enclosure rim height); the bar handle's top is 30 mm above it; a 15 mm locating skirt below it"
    if REFIT:
        objs["base_plate"]["note"] = "the NEW mounting plate (lying on the bench)"
        objs["old_plate"]["bbox_m"] = [round(x, 5) for x in sp["old_plate"]["size"]]
        objs["old_plate"]["label"] = objs["base_plate"]["label"]
        objs["old_plate"]["note"] = "the OLD mounting plate (on the standoff pins inside the enclosure)"
    fx = {"standoff_pin_tops_xyz": [[x, y, round(d["enclosure_floor_z"] + sp["standoffs"]["shoulder_h"] + sp["standoffs"]["pin_h"], 5)] for x, y in d["pin_world_xy"]],
          "standoff_shoulder_z": round(d["enclosure_floor_z"] + sp["standoffs"]["shoulder_h"], 5), "standoff_pin_diameter_m": sp["standoffs"]["pin_d"],
          "socket_center_xy": d["socket_world_xy"], "socket_mouth_z": round(d["socket_mouth_z"], 5),
          "socket_slot_long_axis": "world x (the plug's 24 mm side goes along x)",
          "socket_key": "keyed: a rib on ONE of the two long cavity walls (world +y or -y side; which one is not reported) fits the plug's groove",
          "enclosure_center_xy": sp["enclosure"]["center_xy"], "enclosure_outer_m": sp["enclosure"]["outer"],
          "enclosure_rim_z": round(BT + sp["enclosure"]["outer"][2], 5), "enclosure_floor_z": round(d["enclosure_floor_z"], 5),
          "tall_components_top_z": round(d["enclosure_floor_z"] + sp["components"]["height"], 5),
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    if REFIT:
        tr = sp["scrap_tray"]
        fx["scrap_tray"] = {"center_xy": tr["center_xy"], "inner_size_m": tr["inner"], "floor_top_z": round(tr["floor_z"], 5), "wall_height_m": tr["wall_h"]}
        fx["lid_rest_area_xy"] = sp["lid"]["rest_xy"]
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where an assembly cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    cams = {
        "overview": MAIN_CAM,
        "enclosure": ((0.66, -0.20, 1.42), (0.50, 0.00, 0.80), 18.0),     # from above, into the box
        "slot": ((0.80, 0.12, 1.06), (0.49, 0.12, 0.81), 30.0),           # along the slot between the PSU and the contactor
        "bench": ((0.66, -0.80, 1.22), (0.30, -0.37, 0.78), 22.0),        # the parts on the bench
    }
    if REFIT:
        cams["tray"] = ((0.62, 0.92, 1.28), (0.26, 0.43, 0.78), 20.0)      # the scrap tray and the lid rest area
    return cams

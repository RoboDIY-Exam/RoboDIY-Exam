"""Scene module of the RoboDIY Exam task gel-onto-the-transilluminator.

Slide the agarose gel out of its casting tray onto the transilluminator's glass.

A molecular-biology lab. On the bench stands a UV transilluminator (240 x 200 x 60 mm, its glass top 210 x 170 mm) and,
against its near end, a gel casting tray on a stand: its floor level with the glass (0.5 mm above it), walls 12 mm tall
on three sides, open at the end that meets the glass. In the tray lies a freshly run agarose gel (100 x 70 x 6 mm, 45 g,
slippery): 5 mm from the tray's back wall and 4 mm from each side wall, so nothing as thick as a fingertip gets beside it, and
it is too soft to be pinched or pressed hard (more than 20 N crushes it). It sticks to the tray's floor until pushed
harder than its hold (hidden: 4-8 N); then it slides.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the gel
can touch is a real PhysX collider (the bench, the transilluminator, the tray and its stand: static; the gel: a rigid
body); the room around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the gel's hold on the tray, a fixed joint world -> gel with the
hidden break force (break torque 1e4 N m).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "gel-onto-the-transilluminator"
TITLE = "Gel onto the transilluminator"
GOAL = "Slide the agarose gel out of its casting tray onto the transilluminator's glass."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 84000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the gel's hold on the tray = declared joint (its strength hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the gel sticks to its tray."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.15, -0.75, 1.45), (0.48, 0.0, 0.90), 30.0)
PIP_OFF = (0.10, -0.14, 0.08)
PIP_FOCAL = 45.0
PARTS = {"gel": ROOT + "/Gel"}
SEALABLE = {"gel": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HOLD_J = ROOT + "/Mech/GelHold"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

UV = (0.240, 0.200, 0.060)                    # the transilluminator: x, y, height (its glass top)
GLASS = (0.210, 0.170)                        # its glass: from its -x end along x, centred in y
TRAY_IN = (0.110, 0.078)                      # the casting tray inside: x (from its back wall to its open end), y
WALL_T, WALL_H = 0.003, 0.012                 # its walls: thick, tall (above its floor)
STEP = 0.0005                                 # the tray's floor above the glass
GEL = (0.100, 0.070, 0.006)                   # the gel
GEL_MASS, GEL_MU = 0.045, 0.25
BACK_GAP = 0.005                              # the gel's back edge from the tray's back wall (its sides: 4 mm from the side walls)
HOLD = (4.0, 8.0)                             # how hard the gel sticks (N; hidden)
CRUSH_N = 20.0


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    xe, yc = 0.50 + j(0.010), 0.0 + j(0.015)                     # the glass's -x edge (where the tray's open end meets it); the middle in y
    hold = float(rng.uniform(*HOLD))                             # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    zg = BT + UV[2]; zf = zg + STEP
    gx = xe - TRAY_IN[0] + BACK_GAP + GEL[0] / 2
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + 0.20,
        "uv": {"x0": round(xe, 5), "center_y": round(yc, 5), "size": list(UV), "glass_top_z": round(zg, 5),
               "glass_x": r5([xe, xe + GLASS[0]]), "glass_y": r5([yc - GLASS[1] / 2, yc + GLASS[1] / 2])},
        "tray": {"inner_x": r5([xe - TRAY_IN[0], xe]), "inner_y": r5([yc - TRAY_IN[1] / 2, yc + TRAY_IN[1] / 2]), "floor_z": round(zf, 5),
                 "wall_t": WALL_T, "wall_top_z": round(zf + WALL_H, 5)},
        "gel": {"center_xy": r5([gx, yc]), "size": list(GEL), "mass": GEL_MASS, "mu": GEL_MU, "hold_N": round(hold, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["gel.hold_N (how hard the gel sticks to the tray's floor)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    a benchtop centrifuge and a pipette stand. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2, opacity=None), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # centrifuge (right corner of the bench) and pipette stand (left corner): visual only
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def add_task(A, spec):
    """The transilluminator (a static box, its top the glass; casing, filter lid and buttons visual), the casting tray
    and its stand (static: the stand up to the floor's top, three walls), the gel (a rigid body, origin = the middle of
    its underside; its wells and bands visual), a comb and a glove box (visual)."""
    u = spec["uv"]; xe, yc = u["x0"], u["center_y"]; zg = u["glass_top_z"]; X, Y, H = UV
    case = A.mat("UVCase", (.12, .13, .15), .45, .2); pm = A.pmat("uv_glass", .25, .2)
    P = ROOT + "/UV"
    A.box(P + "/Case", (xe + X / 2, yc, BT + (H - 0.002) / 2), (X, Y, H - 0.002), case, .004)
    A.collider_box(P + "/CaseCol", (xe + X / 2, yc, BT + H / 2), (X, Y, H), pm, .0004)
    A.box(P + "/Glass", (xe + GLASS[0] / 2, yc, zg - 0.001), (GLASS[0], GLASS[1], 0.002), A.mat("UVGlass", (.30, .18, .45), .05, 0.0, emissive=(.25, .05, .45)), .0005)
    A.box(P + "/RimFar", (xe + GLASS[0] + (X - GLASS[0]) / 2, yc, zg - 0.001), (X - GLASS[0], Y, 0.002), case, .0005)
    for k, s_ in enumerate((-1, 1)):
        A.box(P + f"/RimSide{k}", (xe + GLASS[0] / 2, yc + s_ * (GLASS[1] / 2 + (Y - GLASS[1]) / 4), zg - 0.001), (GLASS[0], (Y - GLASS[1]) / 2, 0.002), case, .0005)
    A.box(P + "/Panel", (xe + X - 0.015, yc, zg + 0.0005), (0.02, 0.12, 0.001), A.mat("UVPanel", (.05, .05, .06), .3), .0003)
    for k in range(3):
        A.prism(P + f"/Btn{k}", (xe + X - 0.015, yc - 0.04 + 0.04 * k, zg + 0.002), 0.005, 0.003, A.mat("UVBtn", (.80, .20, .15) if k == 0 else (.7, .7, .7), .4), 16)
    A.box(P + "/Lid", (xe + X + 0.004, yc, zg + 0.09), (0.006, Y, 0.18), A.mat("UVShieldOrange", (.95, .45, .08), .1, 0.0, opacity=0.55), .002)
    # the casting tray and its stand
    t = spec["tray"]; x0 = t["inner_x"][0]; zf = t["floor_z"]; yi = TRAY_IN[1] / 2
    clear = A.mat("TrayAcrylic", (.85, .90, .95), .1, 0.0, opacity=0.55); pt = A.pmat("tray", .25, .2)
    Tn = ROOT + "/Tray"; L = TRAY_IN[0] + WALL_T
    A.box(Tn + "/Stand", (x0 - WALL_T + L / 2, yc, BT + (zf - 0.003 - BT) / 2), (L, TRAY_IN[1] + 2 * WALL_T + 0.02, zf - 0.003 - BT), A.mat("StandGrey", (.55, .57, .60), .5, .3), .003)
    A.box(Tn + "/Floor", (x0 + TRAY_IN[0] / 2, yc, zf - 0.0015), (TRAY_IN[0], TRAY_IN[1], 0.003), clear, .0005)
    A.collider_box(Tn + "/FloorCol", (x0 - WALL_T + L / 2, yc, (BT + zf) / 2), (L, TRAY_IN[1] + 2 * WALL_T, zf - BT), pt, .0004)
    walls = [("Back", (x0 - WALL_T / 2, yc, zf + WALL_H / 2), (WALL_T, TRAY_IN[1] + 2 * WALL_T, WALL_H))]
    for k, s_ in enumerate((-1, 1)):
        walls.append((f"Side{k}", (x0 + TRAY_IN[0] / 2, yc + s_ * (yi + WALL_T / 2), zf + WALL_H / 2), (TRAY_IN[0], WALL_T, WALL_H)))
    for n_, c_, s_ in walls:
        A.box(Tn + "/" + n_, c_, s_, clear, .0005)
        A.collider_box(Tn + "/" + n_ + "Col", c_, s_, pt, .0003)
    # the gel
    g = spec["gel"]; G = PARTS["gel"]; gx, gy = g["center_xy"]; Lx, Ly, Lz = GEL
    S._rigid(A, G, (gx, gy, zf), 0.0, GEL_MASS)
    A.box(G + "/Body", (0.0, 0.0, Lz / 2), GEL, A.mat("Agarose", (.80, .84, .80), .15, 0.0, opacity=0.7), .001)
    A.collider_box(G + "/BodyCol", (0.0, 0.0, Lz / 2), GEL, A.pmat("agarose", GEL_MU, GEL_MU - 0.05, combine="min"), .0003)
    well = A.mat("GelWell", (.25, .28, .30), .3); band = A.mat("GelBand", (.95, .55, .15), .2, 0.0, emissive=(.6, .3, .05))
    for k in range(10):
        yk = -0.0315 + 0.007 * k
        A.box(G + f"/Well{k}", (-Lx / 2 + 0.010, yk, Lz + 0.0002), (0.0015, 0.005, 0.0004), well, .0001)
        for m, xm in enumerate((0.012, 0.030, 0.052) if k % 3 else (0.008, 0.024, 0.040, 0.061)):
            A.box(G + f"/Band{k}_{m}", (-Lx / 2 + 0.010 + xm, yk, Lz + 0.0002), (0.0012, 0.005, 0.0004), band, .0001)
    # a comb and a glove box (visual)
    A.box(ROOT + "/Props/Comb", (x0 - 0.09, yc + 0.10, BT + 0.003), (0.005, 0.09, 0.006), clear, .0005)
    A.box(ROOT + "/Props/Gloves", (0.30, 0.30, BT + 0.045), (0.24, 0.12, 0.09), A.mat("GloveBox", (.20, .45, .80), .6), .004)
    return {"uv": P, "tray": Tn, "gel": G}


def post_build(H, spec):
    """Declared mechanism: the gel's hold on the tray = a fixed joint world -> gel with the hidden break force."""
    stage = H["stage"]; g = spec["gel"]; gx, gy = g["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.FixedJoint.Define(stage, HOLD_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["gel"])])
    k.CreateLocalPos0Attr(Gf.Vec3f(float(gx), float(gy), float(spec["tray"]["floor_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    k.CreateBreakForceAttr(float(g["hold_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"gel_hold": HOLD_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/UV" in p: return "transilluminator"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def gel_geom(spec, st):
    """The gel's footprint: how far inside the glass its corners are (the least, mm; < 0 = a corner off the glass), its
    underside above the glass, its tilt, how far it has moved from where it lay."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); u = spec["uv"]
    corners = [p + R @ np.array([sx * GEL[0] / 2, sy * GEL[1] / 2, 0.0]) for sx in (-1, 1) for sy in (-1, 1)]
    gx0, gx1 = u["glass_x"]; gy0, gy1 = u["glass_y"]
    inside = min(min(c[0] - gx0, gx1 - c[0], c[1] - gy0, gy1 - c[1]) for c in corners)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    g0 = spec["gel"]["center_xy"]
    return {"inside": float(inside), "up": float(p[2] - u["glass_top_z"]), "tilt": tilt,
            "moved": float(math.hypot(p[0] - g0[0], p[1] - g0[1])), "front": float(max(c[0] for c in corners) - u["x0"]),
            "back": float(min(c[0] for c in corners) - u["x0"])}


def extra_state(env):
    """30 Hz: gel_in_glass_mm (how far inside the glass's edges the gel's corners are, the least; < 0 = a corner off the
    glass), gel_up_mm (its underside above the glass), gel_tilt_deg, gel_moved_mm (its middle from where it lay),
    gel_back_mm (its back edge past the glass's near edge). Events: gel_loose (moved 2 mm), gel_on_glass (all on the
    glass)."""
    st = getattr(env, "_gl", None)
    if st is None:
        st = env._gl = {"loose": False, "on": False}
    sp = env.spec; g = gel_geom(sp, env.part_state("gel"))
    if not st["loose"] and g["moved"] > 0.002:
        st["loose"] = True
        env.event("gel_loose", label="the gel slides")
    if not st["on"] and g["inside"] > 0.0 and abs(g["up"]) < 0.002:
        st["on"] = True
        env.event("gel_on_glass", label="the gel is on the glass")
    return {"gel_in_glass_mm": round(1000 * g["inside"], 2), "gel_up_mm": round(1000 * g["up"], 2), "gel_tilt_deg": round(g["tilt"], 2),
            "gel_moved_mm": round(1000 * g["moved"], 2), "gel_back_mm": round(1000 * g["back"], 2)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the gel's hold on the tray is a fixed joint world -> gel with the hidden break force; nothing changes it at run "
                    "time. No pose writes to parts."}


def hud(env):
    try:
        g = gel_geom(env.spec, env.part_state("gel"))
        return f"Measured: gel moved {1000 * g['moved']:.0f} mm"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; u = sp["uv"]; t = sp["tray"]
    gs = env.part_state("gel"); g = gel_geom(sp, gs)
    objs = {"gel": {"pos": np.round(gs["pos"], 5).tolist(), "quat_wxyz": np.round(gs["quat_wxyz"], 5).tolist(), "size_m": list(GEL),
                    "mass_kg": GEL_MASS, "friction": GEL_MU, "in_glass_m": round(g["inside"], 5), "moved_m": round(g["moved"], 5),
                    "crush_N": CRUSH_N,
                    "note": "pos = the middle of its underside; its length along x, its wells at its -x end; it sticks to the tray's "
                            "floor until pushed harder than its hold (not reported); more than 20 N from the robot crushes it"}}
    fx = {"transilluminator": {"x0": u["x0"], "center_y": u["center_y"], "size_m": list(UV), "glass_top_z": u["glass_top_z"],
                               "glass_x_range": u["glass_x"], "glass_y_range": u["glass_y"]},
          "tray": {"inner_x_range": t["inner_x"], "inner_y_range": t["inner_y"], "floor_z": t["floor_z"], "wall_t_m": WALL_T,
                   "wall_top_z": t["wall_top_z"], "open_end": "+x (it meets the glass)"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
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
    return np.asarray(env.part_state("gel")["pos"], float) + np.array([-0.03, 0.0, 0.01])


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "tray_top": ((0.46, 0.0, BT + 0.45), (0.48, 0.0, BT + 0.06), 30.0),
        "tray_side": ((0.45, -0.35, BT + 0.15), (0.48, 0.0, BT + 0.065), 28.0),
        "uv": ((0.85, -0.30, BT + 0.35), (0.58, 0.0, BT + 0.06), 28.0),
    }

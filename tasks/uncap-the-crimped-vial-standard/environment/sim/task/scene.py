"""Scene module of the RoboDIY Exam task uncap-the-crimped-vial.

Take the crimped aluminium cap off the sample vial and drop it in the waste beaker.

A biology lab (the lab of the test-tube tasks). On the epoxy bench in front of the robot stands an aluminium vial block
(bolted down) holding a 20 mm headspace vial: glass, 23 mm across, its 15 mm neck rising 7 mm above its flat shoulder;
on top a crimped aluminium cap 22 mm across and 7 mm tall, its lower edge curled in under the vial's lip. The cap's
skin is smooth (mu 0.15): the stock fingers' squeeze (70 N per jaw) holds at most about 21 N on it, and the crimp lets
go only to a pull up that exceeds a hidden force (30-45 N). Under the cap's curled edge there is a 7 mm gap down to the
vial's shoulder. A glass waste beaker stands on the bench.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the cap and the tools
can touch is a real PhysX collider (the bench top, the block, the vial: its body, shoulder, neck and lip; the cap: its
top disc, a ring of skirt sectors and a ring of curl sectors; the beaker: its floor and a ring of wall sectors); the lab
around is visual only. The block and the vial are static.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the crimp: a breakable D6 joint world -> cap (/World/Cell/Mech/Crimp) that keeps it square on the vial (rotX, rotY,
    rotZ locked) and stops it rising (transZ limited to [-10, 0] mm: the vial's lip carries its weight; its skirt round
    the lip holds it sideways); PhysX breaks it when its force (only a pull up loads it) exceeds the hidden force. The
    cap's curled edge does not collide with the vial's neck (filtered), and the lip bead under the cap is visual only:
    the joint stands in for the crimp.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "uncap-the-crimped-vial"
TITLE = "Uncap the crimped vial"
GOAL = "Take the crimped aluminium cap off the sample vial and drop it in the waste beaker."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 50000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · crimp = declared breakable joint (pull-off force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the crimp holds the cap."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.70, 1.30), (0.46, 0.0, 0.90), 30.0)
PIP_OFF = (0.10, -0.12, 0.06)
PIP_FOCAL = 50.0
PARTS = {"cap": ROOT + "/Cap"}
SEALABLE = {"cap": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
CRIMP_J = ROOT + "/Mech/Crimp"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

BLOCK = (0.080, 0.060, 0.040)                 # the vial block; the vial stands in its middle well
WELL_DEPTH = 0.035                            # the vial's bottom this far below the block's top
VIAL_R, BODY_H = 0.0115, 0.062                # the vial: body radius, its flat shoulder above its bottom
NECK_R, LIP_R, LIP_Z0, LIP_TOP = 0.0075, 0.0085, 0.070, 0.075   # neck, lip bead (from LIP_Z0 to the lip's top)
LIPTOP_R = 0.0065                             # the lip's top face (a collider) that carries the cap
CAP_R, CAP_TOP_T = 0.011, 0.001               # the cap: radius, top disc thickness
SKIRT_IN, CURL_IN, CURL_Z0, CURL_T = 0.0095, 0.0079, 0.069, 0.001   # skirt inner radius; the curl: inner radius, its underside, thickness
CAP_MASS = 0.010
BEAKER_R, BEAKER_H, BEAKER_T = 0.040, 0.060, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.47 + j(0.015), 0.04 + j(0.030)
    kx, ky = 0.40 + j(0.015), -0.20 + j(0.015)
    pull = float(rng.uniform(30.0, 45.0))     # hidden
    vb = BT + BLOCK[2] - WELL_DEPTH           # the vial's bottom
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": vb + LIP_TOP + 0.06,
        "block": {"center_xy": [round(bx, 5), round(by, 5)], "size": list(BLOCK), "top_z": round(BT + BLOCK[2], 5)},
        "vial": {"center_xy": [round(bx, 5), round(by, 5)], "bottom_z": round(vb, 5), "r": VIAL_R,
                 "shoulder_z": round(vb + BODY_H, 5), "neck_r": NECK_R, "lip_top_z": round(vb + LIP_TOP, 5)},
        "cap": {"r": CAP_R, "bottom_z": round(vb + CURL_Z0, 5), "top_z": round(vb + LIP_TOP + CAP_TOP_T, 5),
                "mass": CAP_MASS, "pull_N": round(pull, 3)},
        "beaker": {"center_xy": [round(kx, 5), round(ky, 5)], "r": BEAKER_R, "floor_z": round(BT + BEAKER_T, 5),
                   "rim_z": round(BT + BEAKER_H, 5)},
        "station": {"center_xy": [-0.05, -0.60], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.pull_N (how hard the crimp holds the cap)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles, a benchtop
    centrifuge and a pipette stand. No task collision."""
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
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    # a wash bottle and a rack of clean tubes beside the stand (visual)
    A.prism(P + "/WashBottle", (0.66, -0.20, BENCH_Z + 0.09), 0.035, 0.18, A.mat("WashBottle", (.92, .92, .88), .3, opacity=0.8), 24)
    A.prism(P + "/WashBottleCap", (0.66, -0.20, BENCH_Z + 0.19), 0.012, 0.02, A.mat("WashCapRed", (.75, .12, .10), .4), 16)
    rk = A.mat("TubeRackWhite", (.92, .92, .90), .45); glass = A.mat("CleanGlass", (.86, .90, .92), .1, opacity=0.45)
    A.box(P + "/CleanRack/Base", (0.30, 0.42, BENCH_Z + 0.004), (0.14, 0.05, 0.008), rk, .002)
    A.box(P + "/CleanRack/Top", (0.30, 0.42, BENCH_Z + 0.064), (0.14, 0.05, 0.006), rk, .002)
    for k in range(5):
        A.prism(P + f"/CleanRack/Tube{k}", (0.25 + 0.025 * k, 0.42, BENCH_Z + 0.068), 0.009, 0.12, glass, 20)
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring(A, path, r_in, r_out, z0, z1, pm, n=24, offset=.0003, cx=0.0, cy=0.0):
    """A ring of n convex sectors about a vertical axis at (cx, cy) (in the parent's frame), inner faces tangent to r_in."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            for rr in (r_in / math.cos(half), r_out / math.cos(half)):
                for z in (z0, z1):
                    pts.append([cx + rr * c, cy + rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()


def add_task(A, spec):
    b = spec["block"]; bx, by = b["center_xy"]; btop = b["top_z"]; v = spec["vial"]; vb = v["bottom_z"]
    alu = A.mat("BlockAlu", (.70, .72, .74), .35, .9); dark = A.mat("WellDark", (.10, .10, .11), .6)
    glass = A.mat("VialGlass", (.86, .90, .92), .08, opacity=0.45); sample = A.mat("SampleAmber", (.80, .55, .15), .3, opacity=0.8)
    pm_blk = A.pmat("block_alu", .4, .35); pm_glass = A.pmat("vial_glass", .3, .25)
    P = ROOT + "/Fixture"
    A.box(P + "/Block", (bx, by, BT + BLOCK[2] / 2), BLOCK, alu, .003)
    A.collider_box(P + "/BlockCol", (bx, by, BT + BLOCK[2] / 2), BLOCK, pm_blk, .0003)
    for k, dx in enumerate((-0.026, 0.026)):                         # two empty wells beside it (visual)
        A.prism(P + f"/Well{k}", (bx + dx, by, btop + 0.0002), 0.0118, 0.0003, dark, 32)
    A.prism(P + "/WellRim", (bx, by, btop + 0.0002), 0.0125, 0.0003, dark, 32)
    # the vial (static): body, shoulder, neck, lip; the cap's curl does not collide with the neck (filtered)
    V = ROOT + "/Vial"
    A.prism(V + "/Body", (bx, by, vb + BODY_H / 2), VIAL_R, BODY_H, glass, 40)
    A.prism(V + "/Sample", (bx, by, vb + 0.020), VIAL_R - 0.001, 0.036, sample, 32)
    A.prism(V + "/Neck", (bx, by, vb + (BODY_H + LIP_Z0) / 2), NECK_R, LIP_Z0 - BODY_H, glass, 32)
    A.prism(V + "/Lip", (bx, by, vb + (LIP_Z0 + LIP_TOP) / 2), LIP_R, LIP_TOP - LIP_Z0, glass, 32)
    _prism_hull(A, V + "/BodyCol", [[bx + x, by + y] for x, y in _poly(VIAL_R, 32)], vb, vb + BODY_H, None, pm_glass, .0004, True)
    # colliders: the neck up to the lip's top (the lip bead under the cap is visual only: the joint stands in for the
    # crimp round it), and the lip's top face, which carries the cap
    _prism_hull(A, V + "/NeckCol", [[bx + x, by + y] for x, y in _poly(NECK_R, 32)], vb + BODY_H, vb + LIP_TOP - 0.0002, None, pm_glass, .0003, True)
    _prism_hull(A, V + "/LipTopCol", [[bx + x, by + y] for x, y in _poly(LIPTOP_R, 32)], vb + LIP_TOP - 0.0002, vb + LIP_TOP, None, pm_glass, .0002, True)
    # the cap: a free rigid body on the vial, held by the declared crimp joint
    c = spec["cap"]; PC = PARTS["cap"]
    cp = S._rigid(A, PC, (float(bx), float(by), float(c["bottom_z"])), 0.0, CAP_MASS)
    pm_cap = A.pmat("cap_alu", .15, .12)
    H = LIP_TOP - CURL_Z0                                             # the cap's frame: the curl's underside
    _prism_hull(A, PC + "/TopCol", _poly(CAP_R, 32), H, H + CAP_TOP_T, None, pm_cap, .0003, True)
    _ring(A, PC + "/Skirt", SKIRT_IN, CAP_R, CURL_T, H, pm_cap)
    _ring(A, PC + "/Curl", CURL_IN, CAP_R, 0.0, CURL_T, pm_cap)
    silver = A.mat("CapAlu", (.78, .79, .80), .25, .95); septum = A.mat("SeptumRed", (.70, .15, .12), .6)
    A.prism(PC + "/Shell", (0, 0, (H + CAP_TOP_T) / 2), CAP_R, H + CAP_TOP_T, silver, 48)
    A.prism(PC + "/Septum", (0, 0, H + CAP_TOP_T + 0.0001), 0.0045, 0.0003, septum, 32)
    for k in range(12):                                               # crimp folds (visual)
        a = 2 * math.pi * k / 12
        A.box(PC + f"/Fold{k:02d}", ((CAP_R + 0.0001) * math.cos(a), (CAP_R + 0.0001) * math.sin(a), 0.0015), (0.0004, 0.0012, 0.003),
              A.mat("CapFold", (.62, .63, .65), .35, .95), .0001)
    filt = [Sdf.Path(V + "/NeckCol")]
    UsdPhysics.FilteredPairsAPI.Apply(cp).CreateFilteredPairsRel().SetTargets(filt)
    # the waste beaker (static): a floor and a ring of wall sectors
    k = spec["beaker"]; KB = ROOT + "/Beaker"; kx, ky = k["center_xy"]
    A.xform(KB, (0.0, 0.0, 0.0), 0.0)
    bglass = A.mat("BeakerGlass", (.88, .92, .94), .06, opacity=0.35); pmb = A.pmat("beaker_glass", .35, .3)
    A.prism(KB + "/Glass", (kx, ky, BT + BEAKER_H / 2), BEAKER_R, BEAKER_H, bglass, 48)
    _prism_hull(A, KB + "/FloorCol", [[kx + x, ky + y] for x, y in _poly(BEAKER_R, 32)], BT, BT + BEAKER_T, None, pmb, .0005, True)
    A.xform(KB + "/Walls", (0.0, 0.0, 0.0), 0.0)
    _ring(A, KB + "/Walls", BEAKER_R - BEAKER_T, BEAKER_R, BT, BT + BEAKER_H, pmb, n=24, offset=.0005, cx=kx, cy=ky)
    for i in range(4):                                                # graduation marks (visual)
        A.box(KB + f"/Mark{i}", (kx - BEAKER_R - 0.0002, ky, BT + 0.015 + 0.01 * i), (0.0004, 0.010, 0.0008), A.mat("MarkWhite", (.95, .95, .95), .5), .0001)
    return {"fixture": P, "vial": V, "cap": PC, "beaker": KB}


def post_build(H, spec):
    """Declared mechanism: the crimp = a breakable D6 joint world -> cap (the rotations locked, transZ limited to [-10, 0]
    mm so that only a pull up loads it; the vial's lip carries the cap's weight, its skirt round the lip holds it
    sideways); PhysX breaks it when its force exceeds the hidden force."""
    stage = H["stage"]; c = spec["cap"]; bx, by = spec["vial"]["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, CRIMP_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["cap"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY", "rotZ"):                               # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(bx), float(by), float(c["bottom_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(c["pull_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"crimp": CRIMP_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Beaker" in p: return "beaker"
    if "/Vial" in p: return "vial"
    if "/Fixture" in p: return "block"
    if "/Bench/" in p: return "bench"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cap_geom(spec, st):
    """The cap's lift (mm above where it sat), its tilt (deg), its centre from the beaker's axis (mm) and its lowest point
    above the beaker's floor (mm)."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    lift = 1000.0 * (p[2] - spec["cap"]["bottom_z"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    H = LIP_TOP - CURL_Z0 + CAP_TOP_T
    c = p + R @ np.array([0.0, 0.0, H / 2])
    ring = [np.array([CAP_R * math.cos(a), CAP_R * math.sin(a), z]) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False) for z in (0.0, H)]
    low = min(float((p + R @ v)[2]) for v in ring)
    k = spec["beaker"]
    return lift, tilt, 1000.0 * math.hypot(c[0] - k["center_xy"][0], c[1] - k["center_xy"][1]), 1000.0 * (low - k["floor_z"])


def off_vial(spec, st):
    """The cap is off the vial: its lowest point above the vial's lip, or its centre 30 mm or more from the vial's axis."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    H = LIP_TOP - CURL_Z0 + CAP_TOP_T
    low = min(float((p + R @ np.array([CAP_R * math.cos(a), CAP_R * math.sin(a), z]))[2]) for a in np.linspace(0, 2 * math.pi, 12, endpoint=False) for z in (0.0, H))
    c = p + R @ np.array([0.0, 0.0, H / 2]); vx, vy = spec["vial"]["center_xy"]
    return bool(low > spec["vial"]["lip_top_z"] or math.hypot(c[0] - vx, c[1] - vy) >= 0.030)


def extra_state(env):
    """30 Hz: cap_lift_mm, cap_tilt_deg, beaker_r_mm (its centre from the beaker's axis), beaker_low_mm (its lowest point
    above the beaker's floor), cap_freed (latched: it has risen 1 mm, the crimp let go), cap_off (latched: it has come off
    the vial); the events cap_freed and cap_off."""
    st = getattr(env, "_vc", None)
    if st is None:
        st = env._vc = {"freed": False, "off": False}
    cs = env.part_state("cap")
    lift, tilt, rr, low = cap_geom(env.spec, cs)
    if not st["freed"] and lift > 1.0:
        st["freed"] = True
        env.event("cap_freed", lift_mm=round(lift, 2), label="declared: the crimp let go")
    if st["freed"] and not st["off"] and off_vial(env.spec, cs):
        st["off"] = True
        env.event("cap_off", lift_mm=round(lift, 2), label="the cap is off the vial")
    return {"cap_lift_mm": round(lift, 2), "cap_tilt_deg": round(tilt, 3), "beaker_r_mm": round(rr, 2),
            "beaker_low_mm": round(low, 2), "cap_freed": bool(st["freed"]), "cap_off": bool(st["off"])}


def hud(env):
    try:
        lift = cap_geom(env.spec, env.part_state("cap"))[0]
        return f"Measured: cap {max(0.0, lift):.1f} mm up the vial (6 mm to come off its lip)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec
    s = env.part_state("cap")
    lift = cap_geom(sp, s)[0]
    objs = {"cap": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "r_m": CAP_R,
                    "h_m": round(LIP_TOP - CURL_Z0 + CAP_TOP_T, 5), "curl_inner_r_m": CURL_IN, "mass_kg": CAP_MASS,
                    "lift_m": round(lift / 1000, 5),
                    "note": "pos = the middle of the cap's lower edge (its curl, curled in under the vial's lip; its axis "
                            "vertical); its skin is smooth (mu 0.15); how hard the crimp holds is not reported"}}
    v = sp["vial"]
    fx = {"block": {"center_xy": sp["block"]["center_xy"], "size_m": list(BLOCK), "top_z": sp["block"]["top_z"]},
          "vial": {"center_xy": v["center_xy"], "r_m": VIAL_R, "bottom_z": v["bottom_z"], "shoulder_z": v["shoulder_z"],
                   "neck_r_m": NECK_R, "lip_r_m": LIP_R, "lip_top_z": v["lip_top_z"],
                   "note": "static (it stands in the block's middle well); its flat shoulder is 7 mm below the cap's lower edge"},
          "beaker": {"center_xy": sp["beaker"]["center_xy"], "r_m": BEAKER_R, "floor_z": sp["beaker"]["floor_z"], "rim_z": sp["beaker"]["rim_z"]},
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
    return env.tcp()


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "vial_side": ((0.62, -0.28, BT + 0.09), (0.47, 0.04, BT + 0.075), 30.0),   # low from the side: the gap under the cap
        "vial_top": ((0.54, -0.06, BT + 0.36), (0.47, 0.03, BT + 0.08), 26.0),
    }

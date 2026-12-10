"""Scene module of the RoboDIY Exam task fixture-changeover-shim-and-pin: put the ground shim into the slot of a locator
block, and set the dowel pin into its bore in a locating boss so that it sticks out 12 mm above the counterbore floor.

Coordinates: metres, Z up, robot base on the setup bench (top z = 0.86). Everything a part can touch is a PhysX
collider; the room, the machine and the props are visual only.
Declared mechanisms (real fixture hardware, modelled as fixed-base articulations whose drives give true forces; no joint
references a part):
  - a spring pressure pad in the shim slot (prismatic, spring preload): the shim is clamped by friction, so it does not
    drop in by gravity and has to be pushed down to the slot floor;
  - a spring pressure shoe in the dowel-pin bore wall (prismatic, spring preload), 7-19 mm below the bore mouth: it
    retains the pin, which has to be pressed past it.
The counterbore depth (20-26 mm) is hidden; the bore below it is deeper than the pin needs, so nothing in the bore
stops the pin at the right height.
"""
import math

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "fixture-changeover-shim-and-pin"
TITLE = "Fixture changeover: shim and dowel pin"
GOAL = ("Change over the fixture: put the ground shim into the slot of the locator block, and set the dowel pin into its "
        "hole in the locating boss so that it sticks out 12 mm above the counterbore floor.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · slot pad and bore shoe = declared spring mechanisms"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The pin must stick out 12.0 ± 0.3 mm; the counterbore depth is hidden."
BENCH_Z = 0.86
PLATE_T = 0.030
PT = BENCH_Z + PLATE_T          # fixture plate top
PIN_PROTRUSION = 0.012          # pin top above the counterbore floor
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.50, 0.40, 1.27), (0.36, -0.02, 0.96), 25.0)
PIP_OFF = (0.20, 0.17, 0.12)
PIP_FOCAL = 40.0
PARTS = {"shim": ROOT + "/Shim", "pin": ROOT + "/DowelPin"}
SEALABLE = {"shim": True, "pin": False}
DECLARED_JOINTS = [ROOT + "/Mech/Pad", ROOT + "/Mech/Plunger"]   # spring pad and spring shoe (no joint references a part)
HDRI = S.SKIES + "/Indoor/ZetoCG_com_WarehouseInterior2b.hdr"
PIN_L, PIN_R, PIN_CH = 0.050, 0.0040, 0.0005
SHIM = (0.050, 0.0025, 0.026)   # x (length), y (thickness), z (height)


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the locator, boss and stand positions, the shim's yaw; hidden: the slot width, the
    pad and shoe preloads, and the counterbore depth."""
    rng = np.random.default_rng(2000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    w = float(rng.uniform(0.0029, 0.0032))
    blk_c = [0.47 + j(0.015), -0.075 + j(0.012)]
    boss_c = [0.585 + j(0.015), 0.105 + j(0.012)]
    blk_top = PT + 0.040
    slot_floor = blk_top - 0.030
    boss_top = PT + 0.045
    pad_preload = float(rng.uniform(14.0, 20.0))
    shoe_preload = float(rng.uniform(18.0, 26.0))
    shim_xy, shim_yaw = [0.365 + j(0.008), -0.120 + j(0.008)], j(8.0)
    pin_xy = [0.415 + j(0.008), 0.095 + j(0.008)]
    cbd = float(rng.uniform(0.020, 0.026))         # counterbore depth (hidden)
    cbf = boss_top - cbd
    bore_depth = round(min(0.045, cbf - BENCH_Z - 0.004), 5)
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
        "clear_top_z": boss_top + 0.04,
        "plate": {"center_xy": [0.50, 0.0], "size": [0.40, 0.32, PLATE_T], "top_z": PT},
        "locator": {"center_xy": blk_c, "size": [0.090, 0.060, 0.040], "top_z": blk_top, "slot_width": w, "slot_length": 0.056,
                    "slot_floor_z": slot_floor, "pad": {"x_len": 0.038, "z0": slot_floor + 0.002, "z1": slot_floor + 0.018, "gap_at_stop": 0.00225,
                                                        "preload_N": pad_preload, "k_N_per_m": 20000.0, "travel": 0.0025}},
        "boss": {"center_xy": boss_c, "r": 0.025, "top_z": boss_top, "cb_r": 0.012, "cb_floor_z": cbf, "cb_depth": cbd,
                 "bore_r": 0.00405, "mouth_chamfer": 0.0010, "bore_depth": bore_depth,
                 "plunger": {"depth_below_mouth": 0.013, "shoe_h": 0.012, "shoe_w": 0.002, "shoe_t": 0.002, "protrusion": 0.0006,
                             "preload_N": shoe_preload, "k_N_per_m": 10000.0, "travel": 0.0025}},
        "shim": {"size": list(SHIM), "mass": 0.0255, "mu": 0.30, "stand_xy": shim_xy, "yaw_deg": shim_yaw},
        "pin": {"d": 2 * PIN_R, "length": PIN_L, "chamfer": PIN_CH, "mass": 0.0197, "mu": 0.30, "stand_xy": pin_xy,
                "target_protrusion": PIN_PROTRUSION},
        "station": {"center_xy": [0.12, -0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["locator.slot_width", "locator.pad.preload_N", "boss.plunger.preload_N", "boss.cb_depth", "boss.cb_floor_z",
                   "boss.bore_depth"],
        "derived": {"shim_seated_bottom_z": slot_floor, "pin_mouth_z": cbf, "pin_seated_bottom_z": cbf - bore_depth,
                    "pin_target_top_z": cbf + PIN_PROTRUSION},
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BENCH_Z, BENCH_Z + 0.70]}


# ------------------------------------------------------------------------------------------------ authoring helpers
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _polyprism(A, path, poly, z0, z1, mat, pm=None, offset=.0004):
    h = A.hull(path, [[p[0], p[1], z] for z in (z0, z1) for p in poly], mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    return h


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(48); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def _spring_slider(A, path, base, link, axis_world, travel, preload, k, link_pos):
    """Prismatic joint base->link along axis_world (unit, one of +-x/+-y) with coordinate s = retraction (0 = stop,
    s > 0 pushes the link back by s). Drive: stiffness k, target -preload/k -> force at the stop = preload."""
    st = A.stage
    j = UsdPhysics.PrismaticJoint.Define(st, path)
    j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([link])
    ax = {(1, 0): "X", (-1, 0): "X", (0, 1): "Y", (0, -1): "Y"}[(int(round(axis_world[0])), int(round(axis_world[1])))]
    sign = axis_world[0] + axis_world[1]           # +1: retraction along +axis, -1: along -axis
    j.CreateAxisAttr(ax)
    bp = np.asarray(A.stage.GetPrimAtPath(base).GetAttribute("xformOp:translate").Get(), float)
    lp = np.asarray(link_pos, float)
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, lp - bp))); j.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    lo, hi = (0.0, travel) if sign > 0 else (-travel, 0.0)
    j.CreateLowerLimitAttr(lo); j.CreateUpperLimitAttr(hi)
    j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(k)); d.CreateDampingAttr(60.0)
    d.CreateTargetPositionAttr(float(-sign * preload / k)); d.CreateMaxForceAttr(500.0)
    return path


def add_backdrop(A, spec):
    """Visual-only tool room: grey epoxy floor, light walls, a blue CNC machining centre with a window behind the
    cell, tall SimReady storage cabinets, a tool trolley. No task collision."""
    P = "/World/Room"; info = {"props": []}
    floor = A.mat("EpoxyFloor", (.42, .45, .47), .35, .05)
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), floor, .001, 2.0)
    wall = S.textured(A, "ToolroomWall", S.GENERATED + "/wall_paint.png", rough=0.8, tint=(1.0, 1.0, 1.04))
    X0 = -1.45
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWallL", (0.4, 2.2, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWallR", (0.4, -2.2, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/Skirt", (X0 + 0.006, 0.0, 0.05), (0.012, 6.0, 0.10), A.mat("SkirtGrey", (.25, .27, .3), .6), .001)
    # CNC machining centre (visual): enclosure, window, control pendant, chip conveyor
    blue = A.mat("MachineBlue", (.06, .20, .42), .45, .2); grey = A.mat("MachineGrey", (.62, .64, .66), .4, .3)
    glass = A.mat("MachineGlass", (.25, .30, .33), .05, .0, opacity=0.35)
    mx, my = -0.95, 1.15
    A.box(P + "/CNC/Body", (mx, my, 1.05), (1.0, 1.6, 2.1), grey, .02)
    A.box(P + "/CNC/BlueBand", (mx + 0.502, my, 1.55), (0.01, 1.6, 0.25), blue, .003)
    A.box(P + "/CNC/Door", (mx + 0.505, my - 0.2, 1.0), (0.02, 0.9, 1.0), blue, .006)
    A.box(P + "/CNC/Window", (mx + 0.518, my - 0.2, 1.08), (0.006, 0.55, 0.55), glass, .002)
    A.box(P + "/CNC/Pendant", (mx + 0.56, my + 0.62, 1.35), (0.08, 0.30, 0.42), A.mat("PendantBlack", (.05, .05, .06), .5), .01)
    A.box(P + "/CNC/Screen", (mx + 0.602, my + 0.62, 1.42), (0.004, 0.24, 0.16), A.mat("ScreenGlow", (.1, .2, .3), .2, 0, emissive=(0.4, 1.2, 2.0)), .001)
    A.box(P + "/CNC/Conveyor", (mx + 0.25, my - 0.95, 0.35), (0.5, 0.3, 0.7), grey, .01)
    # tool trolley with tool holders (visual)
    tro = A.mat("TrolleyRed", (.6, .08, .06), .45, .2); chrome = A.mat("Chrome", (.8, .8, .82), .15, 1.)
    tx, ty = 1.15, 1.05
    A.box(P + "/Trolley/Body", (tx, ty, 0.45), (0.5, 0.8, 0.8), tro, .01)
    A.box(P + "/Trolley/Top", (tx, ty, 0.86), (0.52, 0.82, 0.02), A.mat("RubberTop", (.05, .05, .05), .9), .003)
    for k in range(6):
        A.prism(P + f"/Trolley/Holder{k}", (tx - 0.12 + 0.05 * (k % 3), ty - 0.2 + 0.25 * (k // 3), 0.93), 0.022, 0.12, A.mat("HolderBlack", (.06, .06, .07), .4, .5), 24)
    # SimReady cabinets / shelving (visual)
    for name, asset, xy, yaw in [("Shelving", "industrialsteelshelving_a08", (X0 + 0.35, -0.75), 90.0), ("ToteA", "tote_b02", (0.95, -1.85), 0.0),
                                 ("ToteB", "tote_b02", (1.30, -1.85), 0.0), ("Drum", "steeldrum_a03", (1.55, -1.45), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("PanelGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.3, 0.9):
        A.box(P + f"/Panel{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.05), (0.6, 0.6, 0.03), lamp, .003)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.42, .45, .47), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # setup bench: steel frame, beech worktop, robot riser
    beech = A.mat("Beech", (.62, .45, .28), .55)
    frame = A.mat("BenchFrame", (.22, .24, .27), .45, .5)
    x0, x1, y0, y1 = -0.30, 0.90, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), beech, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.05, 0.05, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Shelf", ((x0 + x1) / 2, 0, 0.18), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.02), frame, .002)
    A.box(ROOT + "/Bench/Drawer", (x1 - 0.30, y0 + 0.03, BENCH_Z - 0.10), (0.45, 0.02, 0.12), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.70, .72, .74), stripe=(.10, .35, .80), cabinet=True)
    info["fixture"] = add_fixture(A, spec)
    info["parts"] = add_parts(A, spec)
    return info


def add_fixture(A, spec):
    st = A.stage; out = {}
    alu = S.textured(A, "ToolingPlate", S.TEX + "/ambientCG/Metal009_2K-JPG/Metal009_2K-JPG_Color.jpg", S.TEX + "/ambientCG/Metal009_2K-JPG/Metal009_2K-JPG_Roughness.jpg",
                     S.TEX + "/ambientCG/Metal009_2K-JPG/Metal009_2K-JPG_NormalGL.jpg", uv=(3, 3), tint=(.86, .87, .9))
    oxide = A.mat("BlackOxide", (.07, .07, .08), .35, .7)
    ground = A.mat("GroundSteel", (.55, .56, .58), .25, 1.)
    pm = A.pmat("fixture_steel", .30, .25)
    pl = spec["plate"]; px, py = pl["center_xy"]; Lx, Ly, Tz = pl["size"]
    bo = spec["boss"]; bx, by = bo["center_xy"]
    # tooling plate (visual) + colliders with a 60 x 60 mm opening under the boss (the pin bore runs through it)
    A.box(ROOT + "/Fixture/Plate", (px, py, BENCH_Z + Tz / 2), (Lx, Ly, Tz), alu, .002, .3)
    hx0, hx1, hy0, hy1 = bx - 0.03, bx + 0.03, by - 0.03, by + 0.03
    X0, X1, Y0, Y1 = px - Lx / 2, px + Lx / 2, py - Ly / 2, py + Ly / 2
    for n, (a0, a1, b0, b1) in {"A": (X0, hx0, Y0, Y1), "B": (hx1, X1, Y0, Y1), "C": (hx0, hx1, Y0, hy0), "D": (hx0, hx1, hy1, Y1)}.items():
        A.collider_box(ROOT + f"/Fixture/PlateCol{n}", ((a0 + a1) / 2, (b0 + b1) / 2, BENCH_Z + Tz / 2), (a1 - a0, b1 - b0, Tz), pm)
    for i in range(7):                       # tapped-hole grid (visual)
        for k in range(5):
            xx, yy = X0 + 0.03 + i * 0.056, Y0 + 0.03 + k * 0.065
            if abs(xx - bx) < 0.04 and abs(yy - by) < 0.04: continue
            A.prism(ROOT + f"/Fixture/Tap{i}_{k}", (xx, yy, PT + 0.0002), 0.004, 0.0006, A.mat("TapDark", (.12, .12, .13), .6), 16)
    # ---------------- locator block with the shim slot (along local x) and the spring pressure pad
    lc = spec["locator"]; cx, cy = lc["center_xy"]; bxs, bys, bzs = lc["size"]; w = lc["slot_width"]; Ls = lc["slot_length"]
    top = lc["top_z"]; fl = lc["slot_floor_z"]; pd = lc["pad"]
    P = ROOT + "/Fixture/Locator"
    A.xform(P, (cx, cy, 0.0))
    def bx_(name, c, sz, vis=True):
        if vis: A.box(P + "/" + name, c, sz, oxide, .0005)
        A.collider_box(P + "/" + name + "Col", c, sz, pm, .0005)
    zc = (fl + top) / 2; hz = top - fl
    bx_("Base", (0, 0, (PT + fl) / 2), (bxs, bys, fl - PT))
    bx_("JawB", (0, (w / 2 + bys / 2) / 2, zc), (bxs, bys / 2 - w / 2, hz))                   # +y jaw (fixed)
    rec = 0.003                                                                                   # pad recess depth (y)
    yA0, yA1 = -bys / 2, -w / 2 - rec
    bx_("JawA", (0, (yA0 + yA1) / 2, zc), (bxs, yA1 - yA0, hz))
    yr = -w / 2 - rec / 2
    xp = pd["x_len"] / 2 + 0.001
    bx_("JawAStripL", (-(xp + bxs / 2) / 2, yr, zc), (bxs / 2 - xp, rec, hz))
    bx_("JawAStripR", ((xp + bxs / 2) / 2, yr, zc), (bxs / 2 - xp, rec, hz))
    bx_("JawAUnder", (0, yr, (fl + pd["z0"]) / 2), (2 * xp, rec, pd["z0"] - fl))
    bx_("JawAOver", (0, yr, (pd["z1"] + 0.001 + top) / 2), (2 * xp, rec, top - pd["z1"] - 0.001))
    for sgn in (-1, 1):                                                                           # slot end walls
        bx_(f"End{'P' if sgn > 0 else 'M'}", (sgn * (Ls / 2 + (bxs / 2 - Ls / 2) / 2), 0, zc), (bxs / 2 - Ls / 2, w, hz))
    for sgn in (-1, 1):                                                                           # ground top faces (visual)
        A.box(P + f"/Ground{'P' if sgn > 0 else 'M'}", (0, sgn * (w / 2 + (bys / 2 - w / 2) / 2), top + 0.0002), (bxs - 0.001, bys / 2 - w / 2 - 0.0005, 0.0004), ground, .0001)
    A.prism(P + "/Screw0", (-0.035, 0.022, top + 0.002), 0.0045, 0.004, oxide, 20)
    A.prism(P + "/Screw1", (0.035, 0.022, top + 0.002), 0.0045, 0.004, oxide, 20)
    # spring pad: fixed-base articulation (base under the block) + prismatic link in the recess
    base = _fixed_base_articulation(A, ROOT + "/Mech/Pad", (cx, cy - w / 2 - 0.01, PT + 0.004))
    pad_pos = (cx, cy - w / 2 + (w - pd["gap_at_stop"]) - 0.00125, (pd["z0"] + pd["z1"]) / 2)
    PL = ROOT + "/Mech/Pad/Link"
    S._rigid(A, PL, pad_pos, 0.0, 0.01)
    lo = np.array([-pd["x_len"] / 2, -0.00125, -(pd["z1"] - pd["z0"]) / 2]); hi = -lo
    bar = A.chamfered_bar(PL + "/Shoe", lo, hi, 1, 1, 0.0010, True, A.mat("PadBrass", (.62, .48, .22), .3, 1.))
    A.make_collider(bar, A.pmat("pad", .30, .25), .0004)
    _spring_slider(A, ROOT + "/Mech/Pad/Spring", base, PL, (0, -1), pd["travel"], pd["preload_N"], pd["k_N_per_m"], pad_pos)
    out["locator"] = P; out["pad"] = PL
    # ---------------- locating boss: counterbore + dowel bore + spring ball plunger
    PB = ROOT + "/Fixture/Boss"
    A.xform(PB, (bx, by, 0.0))
    n = 40
    ring = S.ring_colliders(A, PB + "/CB", (0, 0), bo["cb_r"], bo["r"], bo["cb_floor_z"], bo["top_z"], pm, n=n, visual_mat=oxide)
    pl = bo["plunger"]; pz = bo["cb_floor_z"] - pl["depth_below_mouth"]; hh = pl["shoe_h"] / 2
    zb = bo["cb_floor_z"] - bo["bore_depth"]
    win = lambda a: (a < 25.0 or a > 335.0)                        # vertical channel for the spring shoe on +x
    # the shoe channel ends at the shoe bottom on a 0.6 mm x 45 deg lead-in, not a square ledge (a pin edge pressed past
    # the shoe caught on that ledge at 20 mm depth, measured)
    lt = pz - hh
    S.ring_colliders(A, PB + "/BoreLow", (0, 0), bo["bore_r"], bo["r"], zb, lt - 0.0006, pm, n=36, visual_mat=oxide)
    S.cone_ring_colliders(A, PB + "/BoreLowLead", (0, 0), bo["bore_r"], bo["bore_r"] + 0.0006, bo["r"], lt - 0.0006, lt, pm, n=36, visual_mat=oxide)
    S.ring_colliders(A, PB + "/BoreMid", (0, 0), bo["bore_r"], bo["r"], lt, pz + hh + 0.0005, pm, n=36, skip=win, visual_mat=oxide)
    S.ring_colliders(A, PB + "/BoreHigh", (0, 0), bo["bore_r"], bo["r"], pz + hh + 0.0005, bo["cb_floor_z"] - bo["mouth_chamfer"], pm, n=36, visual_mat=oxide)
    S.cone_ring_colliders(A, PB + "/BoreMouth", (0, 0), bo["bore_r"], bo["bore_r"] + bo["mouth_chamfer"], bo["r"], bo["cb_floor_z"] - bo["mouth_chamfer"], bo["cb_floor_z"], pm, n=36, visual_mat=oxide)
    _polyprism(A, PB + "/BoreFloor", _poly(0.0050, 24), zb - 0.003, zb, oxide, pm)
    _polyprism(A, PB + "/Under", _poly(bo["r"], 40), BENCH_Z, zb - 0.003, oxide, pm)
    rim = []
    for k in range(48):                                             # ground top face ring (visual)
        a0, a1 = 2 * math.pi * k / 48, 2 * math.pi * (k + 1) / 48
        rim.append([[bo["cb_r"] * math.cos(a0), bo["cb_r"] * math.sin(a0)], [bo["r"] * math.cos(a0), bo["r"] * math.sin(a0)],
                    [bo["r"] * math.cos(a1), bo["r"] * math.sin(a1)], [bo["cb_r"] * math.cos(a1), bo["cb_r"] * math.sin(a1)]])
    pts, faces = [], []
    for q in rim:
        i0 = len(pts); pts += [[x, y, bo["top_z"] + 0.0002] for x, y in q]; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    A.mesh(PB + "/TopFace", pts, faces, ground, 0.05)
    A.box(PB + "/PlungerBody", (bo["r"] + 0.004, 0, pz), (0.012, 0.008, 0.014), A.mat("PlungerZinc", (.7, .7, .68), .3, 1.), .001)
    # spring pressure shoe in the bore wall (+x): flat face along the pin, 45-degree lead-in at its top
    pbase = _fixed_base_articulation(A, ROOT + "/Mech/Plunger", (bx + 0.012, by, pz))
    shoe_pos = (bx + bo["bore_r"] - pl["protrusion"] + pl["shoe_t"] / 2, by, pz)
    PBL = ROOT + "/Mech/Plunger/Shoe"
    S._rigid(A, PBL, shoe_pos, 0.0, 0.004)
    lo = np.array([-pl["shoe_t"] / 2, -pl["shoe_w"] / 2, -hh]); hi = -lo
    bar = A.chamfered_bar(PBL + "/Face", lo, hi, 0, -1, 0.0014, True, A.mat("ShoeBrass", (.62, .48, .22), .3, 1.))
    A.make_collider(bar, A.pmat("shoe", .30, .25), .0003)
    _spring_slider(A, ROOT + "/Mech/Plunger/Spring", pbase, PBL, (1, 0), pl["travel"], pl["preload_N"], pl["k_N_per_m"], shoe_pos)
    out["boss"] = PB; out["shoe"] = PBL
    # ---------------- part stands (static): shim stand with a 3.6 mm slot, pin stand with an 8.8 mm hole
    sh = spec["shim"]; sx, sy = sh["stand_xy"]
    PS = ROOT + "/Fixture/ShimStand"
    A.xform(PS, (sx, sy, 0.0), sh["yaw_deg"])
    blue = A.mat("StandBlue", (.10, .30, .62), .45, .3)
    for nme, c, sz in [("Base", (0, 0, PT + 0.003), (0.070, 0.030, 0.006)), ("L", (0, -0.0018 - 0.0066, PT + 0.006 + 0.006), (0.070, 0.0132, 0.012)),
                       ("R", (0, 0.0018 + 0.0066, PT + 0.006 + 0.006), (0.070, 0.0132, 0.012))]:
        A.box(PS + "/" + nme, c, sz, blue, .001); A.collider_box(PS + "/" + nme + "Col", c, sz, pm, .0005)
    pn = spec["pin"]; qx, qy = pn["stand_xy"]
    PP = ROOT + "/Fixture/PinStand"
    A.xform(PP, (qx, qy, 0.0))
    S.ring_colliders(A, PP + "/Ring", (0, 0), 0.0044, 0.014, PT, PT + 0.015, pm, n=24, visual_mat=blue)
    return out


def add_parts(A, spec):
    sh = spec["shim"]; Lx, Ty, Hz = sh["size"]; sx, sy = sh["stand_xy"]
    PS = PARTS["shim"]
    S._rigid(A, PS, (sx, sy, PT + 0.006 + Hz / 2), sh["yaw_deg"], sh["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PS)).CreateEnableSpeculativeCCDAttr(True)
    c = 0.0005   # bottom edge chamfers (thickness direction)
    pts = []
    for x in (-Lx / 2, Lx / 2):
        for y in (-Ty / 2, Ty / 2):
            pts.append([x, y, Hz / 2])
            pts.append([x, y, -Hz / 2 + c])
        for y in (-Ty / 2 + c, Ty / 2 - c):
            pts.append([x, y, -Hz / 2])
    steel = A.mat("ShimSteel", (.70, .71, .73), .22, 1.)
    h = A.hull(PS + "/Body", pts, steel)
    A.make_collider(h, A.pmat("shim", sh["mu"], sh["mu"] - .05), .0004)
    A.box(PS + "/Etch", (0.010, -Ty / 2 - 0.00005, 0.004), (0.016, 0.0001, 0.004), A.mat("Etch", (.35, .35, .36), .5, .8), .00002)
    pn = spec["pin"]; qx, qy = pn["stand_xy"]
    PP = PARTS["pin"]
    S._rigid(A, PP, (qx, qy, PT + 0.0005 + PIN_L / 2), 0.0, pn["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PP)).CreateEnableSpeculativeCCDAttr(True)
    n = 32; prof = []
    for z, r in [(-PIN_L / 2, PIN_R - PIN_CH), (-PIN_L / 2 + PIN_CH, PIN_R), (PIN_L / 2 - PIN_CH, PIN_R), (PIN_L / 2, PIN_R - PIN_CH)]:
        prof += [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for k in range(n)]
    hp = A.hull(PP + "/Body", prof, A.mat("PinSteel", (.78, .79, .81), .18, 1.))
    A.make_collider(hp, A.pmat("pin", pn["mu"], pn["mu"] - .05), .0004)
    return {"shim": PS, "pin": PP}


def add_lights(A, spec):
    rects = [("PanelA", (-0.3, 0.0, 2.9), (1.2, 0.6), 1600., 6200.), ("PanelB", (0.9, 0.0, 2.9), (1.2, 0.6), 1600., 6200.),
             ("KeyFront", (2.0, 0.9, 1.9), (1.2, 0.9), 700., 5600.), ("FillRight", (1.2, -1.6, 1.6), (0.9, 0.7), 350., 6500.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.95), dome=(HDRI, 600., 200.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Fixture/Locator" in p or "/Mech/Pad" in p: return "locator"
    if "/Fixture/Boss" in p or "/Mech/Plunger" in p: return "boss"
    if "/Fixture/ShimStand" in p or "/Fixture/PinStand" in p: return "stand"
    if "/Fixture/" in p: return "plate"
    if "/Bench/" in p: return "bench"
    return None


def _quat_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def extra_state(env):
    return {}


def hud(env):
    try:
        sp = env.spec; s = env.part_state("shim"); p = env.part_state("pin")
        Rs = _quat_R(s["quat_wxyz"]); sb = min((np.array(s["pos"]) + Rs @ np.array([0, 0, -SHIM[2] / 2]))[2], 9)
        Rp = _quat_R(p["quat_wxyz"])
        pt = (np.array(p["pos"]) + Rp @ np.array([0, 0, PIN_L / 2]))[2]
        return (f"Measured: shim bottom {1000 * (sb - sp['locator']['slot_floor_z']):+.1f} mm above the slot floor (goal ≤ 0.6) · "
                f"pin protrudes {1000 * (pt - sp['boss']['cb_floor_z']):.2f} mm above the counterbore floor (goal 12.0 ± 0.3)")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; o = {"objects": {}, "fixtures": {}}
    for k in PARTS:
        st = env.part_state(k)
        o["objects"][k] = {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist()}
    o["objects"]["shim"]["size_m"] = list(SHIM); o["objects"]["shim"]["note"] = "pos = centre; local x = length (50 mm), y = thickness (2.5 mm), z = height (26 mm)"
    o["objects"]["pin"]["size_m"] = [2 * PIN_R, PIN_L]; o["objects"]["pin"]["note"] = "pos = centre; local z = pin axis; 0.5 mm x 45 deg chamfer at both ends"
    lc = sp["locator"]; bo = sp["boss"]
    o["fixtures"] = {
        "locator_slot": {"center_xy": [round(v, 5) for v in lc["center_xy"]], "long_axis": "world x", "length_m": lc["slot_length"],
                         "top_z": round(lc["top_z"], 5), "floor_z": round(lc["slot_floor_z"], 5),
                         "note": "slot width ~3 mm (not reported exactly); a spring pressure pad in the -y slot wall clamps the shim"},
        "dowel_bore": {"axis_xy": [round(v, 5) for v in bo["center_xy"]], "boss_top_z": round(bo["top_z"], 5), "counterbore_diameter_m": 2 * bo["cb_r"],
                       "bore_diameter_m": round(2 * bo["bore_r"], 5), "pin_target_protrusion_m": PIN_PROTRUSION,
                       "note": "counterbore depth below the boss top not reported (find it by contact); the bore below it is deeper than "
                               "the pin needs (the pin does not bottom); spring pressure shoe in the bore wall 7-19 mm below the bore mouth"},
        "shim_stand_xy": [round(v, 5) for v in sp["shim"]["stand_xy"]], "pin_stand_xy": [round(v, 5) for v in sp["pin"]["stand_xy"]],
        "fixture_plate_top_z": PT, "worktop_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
        "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return o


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


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a setup bench would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "fixture": ((0.62, -0.40, 1.10), (0.48, 0.0, 0.90), 30.0),
        "slot": ((0.56, 0.06, 1.04), (0.47, -0.075, 0.92), 38.0),
        "bore": ((0.66, 0.22, 1.12), (0.585, 0.105, 0.90), 38.0),
    }

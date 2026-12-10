"""Scene module of the RoboDIY Exam task reset-button-in-a-pinhole.

Reset the router: press its reset button, at the bottom of the pinhole marked RESET, and hold it down for 3 seconds.

An electronics service cell in a warehouse bay (the ESD bench of the fuse and control-box tasks: aluminium profile
frame, grey-green ESD mat, the robot on a riser plate). A Wi-Fi router (200 x 140 x 34 mm, 0.6 kg, two antennas)
lies loose on the bench. In its 1.5 mm top plate, next to a printed RESET mark, is a 2.0 mm pinhole with a small countersink;
below it a 3.2 mm guide tube leads down to the reset button (2.4 mm across), whose top sits a hidden depth below the
top face (6-14 mm): it travels 0.6 mm against a spring (3 N at the end of its travel) to a hard stop.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
can touch is a real PhysX collider (the pinhole is a ring of convex sectors in the router's top plate, continued by a
narrow guide tube down to the button); the bay around the cell is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the reset button is a small rigid body on a D6 joint to the
router that leaves only the push-in travel free (0 to -0.6 mm along the router's z, a hard stop at the end) with a
linear spring drive (5000 N/m, at rest at the top). The router counts a reset when the button has been held at least
0.45 mm in for 3 s without a break. The button's mass and inertia (10 g, 1e-6 kg m2) are raised for solver stability.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "reset-button-in-a-pinhole"
TITLE = "Reset the router through the pinhole"
GOAL = "Reset the router: press its reset button, at the bottom of the pinhole marked RESET, and hold it down for 3 seconds."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 23000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · reset button = declared spring joint (its depth is hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how deep in the pinhole the button sits."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.30), (0.42, 0.0, 0.84), 30.0)
PIP_OFF = (0.10, -0.12, 0.08)
PIP_FOCAL = 60.0
PARTS = {"router": ROOT + "/Router"}
SEALABLE = {"router": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
BUTTON = ROOT + "/ResetButton"
BUTTON_JOINT = ROOT + "/Mech/ButtonSlide"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

ROUTER = (0.200, 0.140, 0.034)                # router body (local x along its long side)
PLATE_T = 0.0015                              # top plate thickness
HOLE_R, SINK_R, SINK_H = 0.0010, 0.0018, 0.0005   # pinhole radius, countersink top radius and depth
GUIDE_RI, GUIDE_RO = 0.0016, 0.0030           # guide tube inside the router, below the plate (wider than the hole)
BTN_R, BTN_H = 0.0012, 0.0030                 # reset button (cap) radius, height
TRAVEL, SPRING = 0.0006, 5000.0               # button travel to the hard stop (m), spring (N/m)
HOLE_LOCAL = (-0.060, 0.045)                  # pinhole in the router frame (on the robot side, left)
HOLD_S, PRESSED_MM, MAX_F_N = 3.0, 0.45, 20.0


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    rxy = [0.48 + j(.020), 0.02 + j(.030)]; ryaw = j(8.0)
    depth = float(rng.uniform(0.006, 0.014))                                           # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + ROUTER[2]
    hx, hy = _rot(ryaw, *HOLE_LOCAL)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": top + 0.06,
        "router": {"center_xy": r5(rxy), "yaw_deg": round(ryaw, 3), "size": list(ROUTER), "top_z": round(top, 5), "mass": 0.6, "mu": 0.5,
                   "hole_local_xy": list(HOLE_LOCAL), "hole_xy": r5([rxy[0] + hx, rxy[1] + hy]), "hole_d": 2 * HOLE_R,
                   "countersink": {"top_d": 2 * SINK_R, "depth": SINK_H}},
        "button": {"depth_m": round(depth, 5), "d": 2 * BTN_R, "h": BTN_H, "travel": TRAVEL, "spring_N_per_m": SPRING, "mass": 0.010},
        "reset": {"hold_s": HOLD_S, "pressed_mm": PRESSED_MM, "max_force_N": MAX_F_N},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["button.depth_m (how far below the router's top face the button sits)"],
    }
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
def add_task(A, spec):
    """The router (a rigid body lying loose on the bench; frame origin = centre of its bottom face) with its pinhole,
    the guide tube down to the button, and the button (a separate small body on the declared slide joint)."""
    r = spec["router"]; b = spec["button"]; rx, ry = r["center_xy"]; yaw = r["yaw_deg"]
    L, W, H = ROUTER; D = b["depth_m"]; hx, hy = HOLE_LOCAL
    body = A.mat("RouterBody", (.10, .11, .12), .45)
    topm = A.mat("RouterTop", (.13, .14, .15), .35)
    white = A.mat("RouterPrint", (.88, .88, .86), .6)
    black = A.mat("PortBlack", (.02, .02, .025), .6)
    pm = A.pmat("router_abs", r["mu"], r["mu"] - .05)
    P = PARTS["router"]
    S.rigid(A, P, (rx, ry, BT), yaw, r["mass"])
    btn_top = H - D                                       # the button's top at rest (router frame)
    zb = btn_top - BTN_H - TRAVEL - 0.0004                # the lower body stops below the button's travel
    # lower body and side walls (the inside between them and the top plate is empty except the guide tube)
    A.box(P + "/Vis/Body", (0, 0, (H - PLATE_T) / 2), (L, W, H - PLATE_T), body, .004)
    A.collider_box(P + "/Col/Lower", (0, 0, zb / 2), (L, W, zb), pm, .0005)
    wt = 0.002
    for n, c, sz in (("Xn", (-L / 2 + wt / 2, 0), (wt, W)), ("Xp", (L / 2 - wt / 2, 0), (wt, W)),
                     ("Yn", (0, -W / 2 + wt / 2), (L - 2 * wt, wt)), ("Yp", (0, W / 2 - wt / 2), (L - 2 * wt, wt))):
        A.collider_box(P + f"/Col/Wall{n}", (c[0], c[1], (zb + H - PLATE_T) / 2), (sz[0], sz[1], H - PLATE_T - zb), pm, .0005)
    # top plate with a 10 x 10 mm opening round the pinhole, filled by the hole's ring and countersink
    q = 0.005; z0p, z1p = H - PLATE_T, H
    pieces = {"S": ((-L / 2, -W / 2), (L / 2, hy - q)), "N": ((-L / 2, hy + q), (L / 2, W / 2)),
              "W": ((-L / 2, hy - q), (hx - q, hy + q)), "E": ((hx + q, hy - q), (L / 2, hy + q))}
    for n, (lo, hi) in pieces.items():
        c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0p + z1p) / 2); sz = (hi[0] - lo[0], hi[1] - lo[1], PLATE_T)
        A.box(P + f"/Vis/Top{n}", c, sz, topm, .0003)
        A.collider_box(P + f"/Col/Top{n}", c, sz, pm, .0005)
    S.ring_colliders(A, P + "/Col/Hole", (hx, hy), HOLE_R, q * 1.45, z0p, z1p - SINK_H, pm, n=16, visual_mat=topm)
    S.cone_ring_colliders(A, P + "/Col/Sink", (hx, hy), HOLE_R, SINK_R, q * 1.45, z1p - SINK_H, z1p, pm, n=16, visual_mat=topm)
    S.ring_colliders(A, P + "/Col/Guide", (hx, hy), GUIDE_RI, GUIDE_RO, btn_top + 0.0003, z0p, pm, n=16)
    A.prism(P + "/Vis/HoleDark", (hx, hy, z0p + 0.0002), HOLE_R * 0.98, 0.0004, black, 16)
    # print round the pinhole (RESET), a row of status LEDs, antennas, ports (visual)
    A.box(P + "/Vis/ResetMark", (hx + 0.009, hy, H + 0.0001), (0.004, 0.012, 0.0002), white, .00005)
    A.box(P + "/Vis/ResetRing", (hx, hy - 0.0045, H + 0.0001), (0.006, 0.0006, 0.0002), white, .00005)
    A.box(P + "/Vis/Brand", (0.040, 0.0, H + 0.0001), (0.030, 0.060, 0.0002), A.mat("RouterBrand", (.55, .58, .62), .3, .6), .00005)
    for k in range(5):
        A.box(P + f"/Vis/Led{k}", (-L / 2 - 0.0002, -0.040 + 0.020 * k, H * 0.6), (0.0006, 0.004, 0.002),
              A.mat(f"Led{k}", (.1, .1, .1), .3, 0, emissive=((.2, 2.5, .4) if k != 3 else (2.5, 1.6, .2))), .0001)
    for k, s in enumerate((-1, 1)):
        A.prism(P + f"/Vis/Antenna{k}", (L / 2 - 0.012, s * (W / 2 - 0.012), H + 0.065), 0.005, 0.13, black, 16)
        A.box(P + f"/Vis/AntennaFoot{k}", (L / 2 - 0.012, s * (W / 2 - 0.012), H + 0.004), (0.014, 0.014, 0.008), black, .002)
    for k in range(4):
        A.box(P + f"/Vis/Port{k}", (L / 2 + 0.0002, -0.035 + 0.022 * k, H * 0.45), (0.0006, 0.014, 0.010), black, .0003)
    # the reset button: a small body on the declared slide (post_build)
    bw = _rot(yaw, hx, hy)
    bp = S.rigid(A, BUTTON, (rx + bw[0], ry + bw[1], BT + btn_top - BTN_H), yaw, b["mass"])
    UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6))
    hull = A.hull(BUTTON + "/Cap", [[BTN_R * math.cos(a), BTN_R * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 13)[:-1] for z in (0.0, BTN_H)],
                  A.mat("ButtonGrey", (.45, .46, .48), .5))
    A.make_collider(hull, A.pmat("button_pc", .4, .35), .0003)
    UsdPhysics.FilteredPairsAPI.Apply(bp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])     # it slides in its own seat
    return {"router": P, "button": BUTTON, "button_top_local_z": btn_top}


def post_build(H, spec):
    """Declared mechanism: the reset button's slide = a D6 joint router -> button that locks everything but the push-in
    travel along the router's z (0 to -0.6 mm, a hard stop at the end), with a linear spring drive (5000 N/m, target 0)."""
    stage = H["stage"]; b = spec["button"]; hx, hy = HOLE_LOCAL
    btn_bottom = ROUTER[2] - b["depth_m"] - BTN_H
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    j = UsdPhysics.Joint.Define(stage, BUTTON_JOINT)
    j.GetBody0Rel().SetTargets([Sdf.Path(PARTS["router"])]); j.GetBody1Rel().SetTargets([Sdf.Path(BUTTON)])
    prim = j.GetPrim()
    for ax in ("transX", "transY", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(prim, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)        # locked
    lz = UsdPhysics.LimitAPI.Apply(prim, "transZ"); lz.CreateLowAttr(-TRAVEL); lz.CreateHighAttr(0.0)
    dz = UsdPhysics.DriveAPI.Apply(prim, "transZ")
    dz.CreateTypeAttr("force"); dz.CreateStiffnessAttr(SPRING); dz.CreateDampingAttr(20.0); dz.CreateTargetPositionAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(btn_bottom))); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateCollisionEnabledAttr(False); j.CreateJointEnabledAttr(True)
    return {"button_slide": str(prim.GetPath())}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/ResetButton" in p: return "button"
    if "/Bench/" in p: return "bench_mat"
    return None


def _quat_rot(q, v):
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return R @ np.asarray(v, float)


def _hole_world(env):
    """The pinhole's axis point on the router's top face, in the world (from the router's current pose)."""
    s = env.part_state("router"); p = np.asarray(s["pos"], float)
    return p + _quat_rot(s["quat_wxyz"], [HOLE_LOCAL[0], HOLE_LOCAL[1], ROUTER[2]])


def _button_in_mm(env):
    """How far the button is pushed in (mm, along the router's z), from the two bodies' poses."""
    btn = getattr(env, "_btn", None)
    if btn is None:
        from isaacsim.core.prims import SingleRigidPrim
        btn = SingleRigidPrim(prim_path=BUTTON, name="reset_button"); btn.initialize(); env._btn = btn
    bp, _ = btn.get_world_pose(); s = env.part_state("router")
    rest = np.asarray(s["pos"], float) + _quat_rot(s["quat_wxyz"], [HOLE_LOCAL[0], HOLE_LOCAL[1], ROUTER[2] - env.spec["button"]["depth_m"] - BTN_H])
    axis = _quat_rot(s["quat_wxyz"], [0.0, 0.0, 1.0])
    return 1000.0 * float(np.dot(rest - np.asarray(bp, float), axis))


def extra_state(env):
    """30 Hz: how far the reset button is in (button_in_mm), how long it has been held at least 0.45 mm in without a
    break (hold_s), whether the router has counted a reset (event router_reset at 3 s)."""
    st = getattr(env, "_rst", None)
    if st is None:
        st = env._rst = {"since": None, "reset": False, "best_hold": 0.0}
    d = _button_in_mm(env); t = float(env.world.current_time)
    if d >= PRESSED_MM:
        if st["since"] is None:
            st["since"] = t
        held = t - st["since"]
    else:
        st["since"] = None; held = 0.0
    st["best_hold"] = max(st["best_hold"], held)
    if not st["reset"] and held >= HOLD_S:
        st["reset"] = True
        env.event("router_reset", held_s=round(held, 2), label="the router counted a reset (button held in for 3 s)")
    return {"button_in_mm": round(d, 3), "hold_s": round(held, 3), "router_reset": bool(st["reset"])}


def hud(env):
    try:
        st = getattr(env, "_rst", None) or {}
        return (f"Measured: reset button {_button_in_mm(env):.2f} mm in (counts from {PRESSED_MM} mm) · held "
                f"{(float(env.world.current_time) - st['since']) if st.get('since') is not None else 0.0:.1f} s of 3 s · "
                f"router {'RESET' if st.get('reset') else 'not reset'}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; r = sp["router"]
    st = env.part_state("router")
    objs = {"router": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                       "size_m": list(ROUTER), "mass_kg": r["mass"],
                       "note": "pos = centre of the router's bottom face (on the bench); local x along its 200 mm side; it lies loose on the bench"}}
    h = _hole_world(env); rs = getattr(env, "_rst", None) or {}
    fx = {"pinhole": {"top_center_xyz": np.round(h, 5).tolist(), "axis": np.round(_quat_rot(st["quat_wxyz"], [0, 0, 1]), 5).tolist(),
                      "diameter_m": 2 * HOLE_R, "countersink_top_diameter_m": 2 * SINK_R, "countersink_depth_m": SINK_H,
                      "local_xy": list(HOLE_LOCAL),
                      "note": "below the 1.5 mm top plate a 3.2 mm guide tube leads down to the reset button (2.4 mm across); how deep the button sits is not reported; it travels "
                              "0.6 mm in against a spring (3 N at the hard stop)"},
          "reset": {"button_in_mm": round(_button_in_mm(env), 3), "router_reset": bool(rs.get("reset", False)),
                    "needs": "the button held at least 0.45 mm in for 3 s without a break; more than 20 N on the button breaks it"},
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
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service cell would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    t = BT + ROUTER[2]
    return {
        "overview": MAIN_CAM,
        "router": ((0.58, -0.22, t + 0.30), (0.46, 0.04, t), 26.0),          # from above, onto the router's top face
        "pinhole": ((0.44, -0.02, t + 0.12), (0.42, 0.065, t), 45.0),        # close, onto the RESET corner
    }

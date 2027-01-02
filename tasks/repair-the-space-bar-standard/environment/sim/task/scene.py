"""Keyboard service jig. Dimensions of the keyboard assembly below are in mm.
The sockets, cranks, stop tabs and slide windows all transmit load by collision.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "repair-the-space-bar"
TITLE = "Repair a keyboard space bar"
GOAL = "Repair the sticking space bar and demonstrate that it works from both ends."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "Declared spring slides, post ribs and wire bearings · tool station service"
INTRO_LINE = "Find the escaped tip and check both strokes before refitting the cap."
BT = 0.78
Z = .840
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((.84, -.60, 1.31), (.42, .005, .84), 41.)
PIP_OFF = (.018, -.058, .162)
PIP_FOCAL = 47.
POSTS = ("left", "switch", "right")
XS = (-48, 0, 48)
PARTS = {n: ROOT + "/" + n.capitalize() for n in (*POSTS, "cap", "wire")}
# The two spring clips have fixed central origins. Neither origin identifies
# which side of its insert carries the load-bearing pad.
PARTS.update({n + "_clip": ROOT + "/" + n.capitalize() + "Clip" for n in ("left", "right")})
SEALABLE = dict.fromkeys(PARTS, False)
MECH = ROOT + "/Mech/"
DECLARED_JOINTS = [MECH]
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = IK_SMOOTH = True
KEYS = ROOT + "/Keyboard"
TRAY = ROOT + "/Cradle"


def make_spec(seed, variant=None):
    rng = np.random.default_rng(83000 + int(seed))
    x, y = np.round(rng.uniform([.426, .053], [.454, .077]), 5).tolist()
    side = int(rng.choice([-1, 1]))
    # Both the initial axle and the balanced position must fit between
    # the clip stops. Otherwise a bend can spawn inside a retaining tab.
    escape = float(rng.uniform(2.35, 5.70))
    bias = round(side * float(rng.uniform(-4.2, 4.2-escape)), 3)
    preload = rng.uniform(5.0, 8.2, 3).round(3).tolist()
    # Service replacements come from different stem profiles. A depth
    # carried across from one pilot cannot safely test the pair.
    pilots = rng.uniform(6.2, 8.45, 2)
    while abs(pilots[0] - pilots[1]) < 1.35:
        pilots = rng.uniform(6.2, 8.45, 2)
    return {"seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT,
            "robot_base": [0., 0., BT + .008], "clear_top_z": .920,
            "origin": [x, y, Z], "cradle": [x, y - .155, .813],
            "bias_mm": bias, "shift_mm": bias + side * escape,
            "preload_N": preload,
            # Two replacement stem patterns fit the same socket. The shoulder
            # and spring ribs keep their datums, only the pilot tops differ.
            "pilots_mm": pilots.round(3).tolist(),
            "backed_side": rng.choice([-1, 1], size=2).tolist(),
            "hidden": ["preload_N", "shift_mm", "bias_mm", "pilots_mm", "backed_side"],
            "station": {"center_xy": [-.02, -.60], "top_z": BT + .32, "opening": [.25, .15], "depth": .27}}


def workspace(spec):
    return {"x": [-.45, .95], "y": [-.80, .80], "z": [.775, 1.53]}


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
def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 2 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def mm(v):
    return tuple(float(x) * .001 for x in v)


def at(sp, *v):
    return tuple(a + b for a, b in zip(sp["origin"], mm(v)))


def block(A, path, c, size, mat, pm=None, bevel=.18):
    A.box(path, mm(c), mm(size), mat, bevel * .001)
    if pm:
        A.collider_box(path + "Col", mm(c), mm(size), pm, .0002)


def add_task(A, sp):
    A.xform(KEYS, sp["origin"])
    A.xform(TRAY, sp["cradle"])
    shell = A.mat("Case", (.045, .066, .09), .42)
    top = A.mat("Key", (.13, .18, .23), .42)
    white = A.mat("Legend", (.96, .94, .79))
    blue = A.mat("Enamel", (.038, .25, .43))
    brass = A.mat("Brass", (.95, .45, .09), .35, .65, emissive=(.08, .042, .006))
    grey = A.mat("Aluminum", (.45, .52, .59), .32, .7)
    red = A.mat("Signal", (.98, .19, .046), emissive=(.055, .009, .002))
    pm = A.pmat("case", .5, .4)
    block(A, KEYS + "/Plinth", (0, 20, -40), (218, 103, 40), shell, pm, 3)
    block(A, KEYS + "/Plate", (0, 20, -19), (214, 100, 2), grey, pm, .6)
    # A training keyboard section, with inspection ports through the adjoining rows.
    for row, y in enumerate((-23, 23, 42, 61)):
        for k in range(11):
            x = (k - 5) * 19
            p = KEYS + f"/Rows/K{row}_{k}"
            if abs(x) > 60:
                block(A, p + "Foot", (x, y, -12), (14, 13, 12), shell, pm)
            port = row == 0 and abs(x) <= 60
            block(A, p, (x, y, 7 if port else 2), (17.5, 17, 6 if port else 16), top, pm, 1.2)
            block(A, p + "Ink", (x - 4, y + 4, 10.06), (3 + k % 3, .9, .12), white, bevel=.02)
        block(A, KEYS + f"/RowBeam{row}", (0, y, -4 if row else 4), (172, 14, 4), shell, pm)
    for i, sign in enumerate((-1, 1)):
        for j in range(2):
            block(A, KEYS + f"/Modifier{i}_{j}", (sign * (83 + j * 17), 0, -4 if j else -7), (15, 19, 28 if j else 22), top, pm, 1.)
    block(A, KEYS + "/Lamp", (100, 0, 10.14), (10, 4, .28), A.mat("Lamp", (.02, .19, .11), emissive=(0., .03, .01)))
    for name, y in (("Patch", -6), ("Seat", 6), ("Grip", -12)):
        block(A, KEYS + "/" + name, (100, y, 10.14), (7, 3, .28),
              A.mat(name, (.06, .07, .08), emissive=(.01, .01, .01)))
    block(A, TRAY + "/Base", (0, 0, -19.5), (162, 52, 27), blue, pm, 2.)
    for i, s in enumerate((-1, 1)):
        block(A, TRAY + f"/Seat{i}", (s * 23, 0, -3), (14, 22, 6), brass, pm)
        block(A, TRAY + f"/Fence{i}", (s * 73, 0, 0), (5, 46, 12), blue, pm, 1)
        block(A, TRAY + f"/Stripe{i}", (0, 22*s, -5.92), (130, 1, .16), white)
    for i, x in enumerate(XS):
        slider(A, sp, i, x, white, grey, red)
    equaliser(A, sp, brass, grey)
    keycap(A, sp, white, blue)
    return PARTS


def slide(A, name, body, xyz, axes, parent=None):
    """D6 slide or cylindrical bearing. Each free axis has limits and a spring or dashpot."""
    j = UsdPhysics.Joint.Define(A.stage, MECH + name)
    if parent:
        j.GetBody0Rel().SetTargets([Sdf.Path(parent)])
    j.GetBody1Rel().SetTargets([Sdf.Path(body)])
    p = j.GetPrim()
    for ax in ("transX", "transY", "transZ", "rotX", "rotY", "rotZ"):
        limit = UsdPhysics.LimitAPI.Apply(p, ax)
        lo, hi = (1., -1.)
        if ax in axes:
            lo, hi, k, d, target = axes[ax]
            drive = UsdPhysics.DriveAPI.Apply(p, ax)
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(k)
            drive.CreateDampingAttr(d)
            drive.CreateTargetPositionAttr(target)
            if name == "Clips" and ax == "transX":
                drive.CreateMaxForceAttr(.10)
        limit.CreateLowAttr(lo)
        limit.CreateHighAttr(hi)
    PhysxSchema.PhysxJointAPI.Apply(p)
    j.CreateLocalPos0Attr(Gf.Vec3f(*xyz))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.))
    j.CreateLocalRot0Attr(Gf.Quatf(1., 0., 0., 0.))
    j.CreateLocalRot1Attr(Gf.Quatf(1., 0., 0., 0.))
    j.CreateCollisionEnabledAttr(False)


def slider(A, sp, i, x, white, grey, red):
    n = POSTS[i]
    p = PARTS[n]
    pos = at(sp, x, -1.5, 0)
    body = S.rigid(A, p, pos, 0., .014)
    UsdPhysics.MassAPI(body).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6))
    slide(A, "Slide" + n, p, pos, {"transZ": (-.004, .0007, 350., 5., .0019)})
    pm = A.pmat("nylon", .17, .12, "min")
    height = sp["pilots_mm"][i//2] if x else 7.6
    land = height if not x else height - 2.6
    block(A, p + "/Land", (0, 0, land/2), (4.8, 4.8, land), red, pm)
    if x:
        spring_clip(A, sp, i, height, red, pm)
    block(A, p + "/Band", (0, 0, 1), (4.88, 4.88, 1.3), white)
    block(A, p + "/Shoulder", (0, 0, -1), (10, 9, 2), red, pm)
    block(A, p + "/Stem", (0, 0, -6), (6, 6, 8), red, pm)
    block(A, p + "/Lug", (0, 0, -8.8), (11, 5, 2), red, pm)
    stop = KEYS + "/Stop" + n
    for k, s in enumerate((-1, 1)):
        block(A, stop + f"/Catch{k}", (x + s * 4.65, -1.5, -7), (2.5, 5, 1.6), grey, pm)
    block(A, KEYS + "/Guide" + n, (x, -1.5, -16.6), (13, 9, 2.8), grey, pm)
    # A pair of opposing spring ribs inside each hollow skirt.
    for k, s in enumerate((-1, 1)):
        r = MECH + f"Rib{i}_{k}"
        o = (s * 2.5, 0, 4.7)
        rb = S.rigid(A, r, at(sp, x + o[0], -1.5, o[2]), 0, .005)
        UsdPhysics.MassAPI(rb).CreateDiagonalInertiaAttr(Gf.Vec3f(3e-7))
        travel = sorted((s * -.0006, s * .00038))
        slide(A, f"Grip{i}_{k}", r, mm(o), {"transX": (*travel, 6500., 14., s * sp["preload_N"][i]/6500.)}, p)
        pts = [mm((s * a, b, z)) for a, z in ((-.6,-1.7),(.5,-1.7),(.5,1.25),(-.15,2),(-.6,2)) for b in (-1.7, 1.7)]
        A.make_collider(A.hull(r + "/Rib", pts, white), A.pmat("rib", .43, .4), .00015)
    if not x:
        return
    sign = x / 48
    mouth = sign * 5 + sp["bias_mm"]
    loose = (sp["shift_mm"] - sp["bias_mm"]) * sign > 0
    depth = 4.2 if loose else 9.1
    mid = mouth - sign * depth/2
    block(A, p + "/Web", (mid, 4.1, -4.5), (depth, 2.6, 7), red, pm)
    for cap, z in (("Roof", -5.05), ("Floor", -9.05)):
        block(A, p + "/" + cap, (mid, 7.9, z), (depth, 5.4, 1.2), red, pm)
    # The retaining lip on one replacement insert stands higher than its mate.
    if loose:
        block(A, p + "/Lip", (mouth - sign*.35, 7.9, -8.28), (.7, 5.4, .34), white, pm, .05)
    # The narrow return is a cantilever from the roof, clear of the floor.
    block(A, p + "/Cheek", (mouth - sign*(depth-.35), 7.9, -6.8), (.7, 1.4, 2.4), red, pm, .08)
    block(A, p + "/Flag", (-sign*3, -4, -1), (3, 1.6, 1), white, pm)
    block(A, KEYS + "/Tab" + n, (x - sign*17, -5, -1.4), (4, 3, 2),
          A.mat("Tab" + n, (.06, .3, .22), emissive=(.01, .08, .02)), pm)
    block(A, KEYS + "/Beacon" + n, (sign*83, 0, 4.15), (7, 4, .3), A.mats["Tab"+n])
    for k in range(5):
        block(A, KEYS + f"/Scale{n}{k}", (x - sign*7, -6.6, -1-k), (3 if k in (0, 3) else 1.6, .25, .24), white)


def spring_clip(A, sp, i, height, nylon, pm):
    """A replacement insert with a split pilot and a spring service tab.
    The other tab is backed inside the slide. Both have the same exposed face.
    """
    n = POSTS[i]
    body, clip = PARTS[n], PARTS[n + "_clip"]
    x = XS[i]
    backed = sp["backed_side"][i//2]
    rb = S.rigid(A, clip, at(sp, x, -1.5, 0), 0., .002)
    UsdPhysics.MassAPI(rb).CreateDiagonalInertiaAttr(Gf.Vec3f(2.e-7))
    slide(A, "ClipFlex" + n, clip, (0.,0.,0.),
          {"transZ": (-.0012, 0., 420., .85, .00012)}, body)
    # Two prongs of the spring clip project above a guide inside the pilot.
    for j, sign in enumerate((-1, 1)):
        block(A, clip + f"/Prong{j}", (0, sign*1.35, height-.4),
              (2.2, 2.1, .8), nylon, pm, .1)
        block(A, clip + f"/Guide{j}", (0, sign*1.35, height-1.55),
              (1.85, 1.5, 2.3), nylon)
    block(A, body + "/Bridge", (0,-3,-1), (23,3.8,1.6), nylon, pm)
    pads = A.mat("ServicePads", (.26,.74,.69), emissive=(.03,.17,.15))
    top = height - 2.
    for sign in (-1, 1):
        owner = body if sign == backed else clip
        block(A, owner + "/Pad", (sign*10,-3,top-.55), (4.6,4.2,1.1), pads, pm)
        # Identical plungers pass through the top of the shoulder. The spring
        # clip is linked below the surface, inside the shoulder moulding.
        block(A, owner + "/Plunger", (sign*10,-3,(top-1.1)/2),
              (2.4,2.4,top-1.1), nylon, pm)
    lamp = A.mat("Flex" + n, (.09,.04,.12), emissive=(.02,.01,.03))
    block(A, KEYS + "/FlexLamp" + n, (x, -11, 3), (4,2,.6), lamp)
    block(A, KEYS + "/FrontFlex" + n, (x, -31.8, -24), (8,.6,4), lamp)


def equaliser(A, sp, brass, grey):
    p = PARTS["wire"]
    pos = at(sp, sp["shift_mm"], -8.2, -7)
    rb = S.rigid(A, p, pos, 0., .009)
    UsdPhysics.MassAPI(rb).CreateDiagonalInertiaAttr(Gf.Vec3f(8e-7, 1.5e-5, 1.5e-5))
    slide(A, "Clips", p, at(sp, 0, -8.2, -7),
          {"transX": (-.00425, .00425, 0., 1500., 0.), "rotX": (-22., 9., 0., .00025, 0.)})
    pm = A.pmat("polished", .08, .06, "min")
    # Square spring wire with narrower flattened bearing tips.
    block(A, p + "/Axle", (0,0,0), (120,2,2), brass, pm, .38)
    sleeve = A.mat("WireSleeve", (.08, .64, .66), .6, emissive=(.01, .11, .12))
    ink = A.mat("WireWitness", (.98, .98, .90), .45, emissive=(1.3,1.3,1.15))
    for i, s in enumerate((-1, 1)):
        block(A, p + f"/Bend{i}", (s*60,7.35,0), (2,14.7,2), brass, pm, .38)
        block(A, p + f"/Tip{i}", (s*55.4,14.7,0), (9.2,1.6,1.8), brass, pm, .28)
        # Colour the sleeved straight runs. Their outer surfaces are the
        # existing wire colliders. The elbow and axle are exposed metal.
        block(A, p + f"/BendSleeve{i}", (s*60,7.4,0), (2.04,12.7,2.04), sleeve, bevel=.12)
        block(A, p + f"/TipSleeve{i}", (s*54.8,14.7,0), (8.,1.64,1.84), sleeve, bevel=.12)
        # The white band's outer edge crosses the mouth at 1.95 mm.
        block(A, p + f"/Witness{i}", (s*(50.8+1.35),14.7,0), (1.2,1.68,1.88), ink, bevel=.01)
        block(A, KEYS + f"/Clip{i}", (s*25, -8.2, -4.9), (5, 4, 1.6), grey, pm)
        block(A, KEYS + f"/ClipBase{i}", (s*25, -8.2, -13.2), (5, 4, 9.6), grey, pm)


def keycap(A, sp, white, blue):
    p = PARTS["cap"]
    S.rigid(A, p, sp["origin"], 0., .032)
    pm = A.pmat("keyABS", .48, .42)
    block(A, p + "/Crown", (0, 0, 9.5), (132, 20, 2), white, pm, .65)
    for i, s in enumerate((-1, 1)):
        block(A, p + f"/Skirt{i}", (0, s*9, 4.25), (132, 2, 8.5), white, pm)
        block(A, p + f"/End{i}", (s*65, 0, 4.25), (2, 16, 8.5), white, pm)
        A.prism(p + f"/Dot{i}", mm((s*55, 0, 10.56)), .0024, .00012, blue)
    block(A, p + "/Legend", (0, 0, 10.56), (17, .9, .12), blue)
    for i, x in enumerate(XS):
        for j, s in enumerate((-1, 1)):
            for axis in (0, 1):
                # A continuous square land with flared lead, 6 mm across flats.
                pts = []
                for a, z in ((3.85, 0), (4.35, 0), (4.35, 8.5), (3, 8.5), (3, 1.6)):
                    for b in (-4.35, 4.35):
                        u, v = (a*s, b) if axis == 0 else (b, a*s)
                        pts.append(mm((x+u, v-1.5, z)))
                A.make_collider(A.hull(p + f"/Socket{i}_{j}_{axis}", pts, blue), pm, .00015)


def name_of(path):
    for n in POSTS:
        if "/Stop" + n in path:
            return "stop_" + n
    if "/Mech/Rib" in path:
        return "rib" + path.split("/Mech/Rib")[1].split("/")[0]
    for token in ("Bench", "Cradle", "Keyboard"):
        if "/" + token + "/" in path:
            return token.lower()


def state(env):
    x, y, z = env.spec["origin"]
    obj = {n: env.part_state(n) for n in PARTS}
    c = obj["cap"]
    w, a, b, d = c["quat_wxyz"]
    X = np.array([1-2*(b*b+d*d), 2*(a*b+w*d), 2*(a*d-w*b)])
    Y = np.array([2*(a*b-w*d), 1-2*(a*a+d*d), 2*(b*d+w*a)])
    rel = (np.array(c["pos"]) - [x,y,z])*1000
    disp = [(z-obj[n]["pos"][2])*1000 for n in POSTS]
    sockets = [rel + u*X - 1.5*Y - [u,-1.5,-v] for u, v in zip(XS, disp)]
    wire = obj["wire"]
    q = wire["quat_wxyz"]
    shift = (wire["pos"][0]-x)*1000 - env.spec["bias_mm"]
    tip_z = (wire["pos"][2]-z)*1000 + 14.7*2*(q[0]*q[1]+q[2]*q[3])
    return {"clip_flex_mm": [(obj[n]["pos"][2] - obj[n+"_clip"]["pos"][2])*1000
                             for n in ("left","right")], "stroke": disp, "skirt": [list(v) for v in sockets],
            "overlap": [2.2+shift, 2.2-shift], "tip_height": [tip_z+7.05+disp[i] for i in (0,2)],
            "dot": [-(rel[2]+u*X[2]+10.5*(1-2*(a*a+b*b)-1)) for u in (-55,55)],
            "upright": 1-2*(a*a+b*b), "lamp": disp[1] >= 2}


def on_contact_wants(a, b):
    return "cap" in (a, b) or ("wire" in (a,b) and
                               any(n.startswith(("tool:", "robot:")) for n in (a,b)))


def sleeve_contact(env, points):
    # A bend runs along local Y, its tip along local X. Resolve the net
    # impulse across each flat in this collider pair. Collider order can
    # reverse between manifolds. Opposing jaws load different flats.
    step = env.world.current_time
    if getattr(env, "_wire_step", None) != step:
        wire = env.part_state("wire")
        w,x,y,z = wire["quat_wxyz"]
        Q = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
        env._wire_frame = np.array(wire["pos"]), np.eye(3) + 2*(Q@Q-w*Q)
        env._wire_step = step
    origin, inv = env._wire_frame
    if not hasattr(env, "_sleeve"):
        env._sleeve = {}
    faces = {}
    for pos, impulse in points:
        u,v,h = inv @ ((np.asarray(pos)-origin)*1000)
        end = int(u > 0)
        if 1.05 <= v <= 13.75 and abs(abs(u)-60) <= 1.3:
            face = abs(u)-60
            axis, section = 0, "bend"
        elif 50.8 <= abs(u) <= 58.8 and abs(v-14.7) <= 1.05:
            face = v-14.7
            axis, section = 1, "tip"
        else:
            continue
        if abs(face) < (.65 if section == "bend" else .45):
            continue
        key = (end, section, face > 0)
        faces[key] = faces.get(key, 0.) + float(inv[axis] @ impulse)
    for (end,section,face), impulse in faces.items():
        key = "sleeve_" + ("right" if end else "left") + "_" + section
        env._sleeve[key] = env._sleeve.get(key, 0.) + abs(impulse)*30


def on_contact(env, a, b, points, friction=()):
    """Resolve contact positions and impulses at their physics-step pose."""
    if "cap" not in (a,b):
        sleeve_contact(env, points)
        return
    other = b if a == "cap" else a
    hand = other.startswith(("tool:", "robot:"))
    if not (hand or other.startswith("rib") or other.removesuffix("_clip") in POSTS):
        return
    # A rising crown can move farther than the top-face allowance in a
    # trace interval. Share a pose only across manifolds in the same step.
    step = env.world.current_time
    if getattr(env, "_cap_step", None) != step:
        c = env.part_state("cap")
        w,x,y,z = c["quat_wxyz"]
        Q = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
        env._cap_frame = np.array(c["pos"]), np.eye(3) + 2*(Q@Q-w*Q)
        env._cap_step = step
    origin, inv = env._cap_frame
    if not hasattr(env, "_hits"):
        env._hits = []
    manifold = len(env._hits)
    for pos, imp in points:
        if hand or abs(imp[2]) > 1e-8:
            local = inv @ ((np.asarray(pos)-origin)*1000)
            transverse = float(inv[1] @ imp) if hand else 0.
            env._hits.append((other, local, imp[2], transverse, manifold))


def signal(env, name, color):
    if env._lights.get(name) != color:
        attr = env.stage.GetPrimAtPath(ROOT + "/Looks/" + name + "/Surface").GetAttribute("inputs:emissiveColor")
        attr.Set(Gf.Vec3f(*color))
        env._lights[name] = color


def extra_state(env):
    r = state(env)
    # Platform net is the sum over eight physics steps, signed on the
    # alphabetically first body. A post pushes up on a missed cap rim.
    def net(a, b, axis):
        pair = env.contact_tick.get("|".join(sorted((a, b))), {})
        return pair.get("net", (0.,0.,0.))[axis]/8

    loads = {}
    for n in ("left", "right"):
        loads["barb_" + n] = max(0., -net(n, "stop_" + n, 2))
        loads["cheek_" + n] = abs(net(n, "wire", 0))
    # Direct presses bypass the shoulder. Include the ribs, which are
    # separate contact bodies. Net is signed on the sorted first body.
    for i in (0, 2):
        n = POSTS[i]
        push = 0.
        clip_push = 0.
        for pair, data in env.contact_tick.items():
            a,b = pair.split("|")
            for part,other,sign in ((a,b,1.),(b,a,-1.)):
                if other.startswith(("robot:", "tool:")):
                    force = -sign * data["net"][2]/8
                    if part == n or part.startswith(f"rib{i}_") or part == n + "_clip":
                        push += force
                    if part == n + "_clip":
                        clip_push += force
        loads["clip_"+n] = max(0., clip_push)
        loads["pilot_"+n] = max(0., push)

    for end in ("left", "right"):
        for section in ("bend", "tip"):
            key = "sleeve_" + end + "_" + section
            loads[key] = getattr(env, "_sleeve", {}).pop(key, 0.)
    touch = [0., 0., 0.]
    walls = {}
    rim = [set() for _ in POSTS]
    off_peak, off_radius, off_height, nearest = 0., 0., None, None
    if getattr(env, "_hits", []):
        for other, (u,v,h), impulse, transverse, manifold in env._hits:
            if other.startswith(("tool:", "robot:")):
                # Both jaws have the same name. Sum the transverse impulse
                # per manifold on each outside face. All push inward there,
                # but raw vector signs depend on collider order.
                if abs(v) >= 9.:
                    key = manifold, v > 0
                    walls[key] = walls.get(key, 0.) + transverse
                if abs(impulse) <= 1e-8:
                    continue
                # Leave room for a finite contact patch around the printed dot.
                radius = math.hypot(abs(u)-55, v)
                inside = h > 10 and radius <= 6.2
                if not inside and abs(impulse) > off_peak:
                    off_peak, off_radius, off_height = abs(impulse), radius, h
                    nearest = "right" if u > 0 else "left"
                touch[int(u > 0) if inside else 2] += abs(impulse)*30
            elif abs(impulse) > 1e-8:
                i = int(other[3]) if other.startswith("rib") else POSTS.index(other.removesuffix("_clip"))
                dx,dy,gap = r["skirt"][i]
                if gap > .6 and max(abs(dx),abs(dy)) > .6 and h < 1.65 and abs(u-XS[i]) < 4.6 and abs(v+1.5) < 4.6:
                    # Locate the bearing pairs here. The hook supplies raw
                    # impulses in collider order, so take signs from net.
                    rim[i].add(other)
        env._hits.clear()
    loads["skirt_squeeze"] = 30 * sum(abs(v) for v in walls.values())
    for i,n in enumerate(POSTS):
        loads["rim_" + n] = max(0., sum(net("cap", body, 2) for body in sorted(rim[i])))

    if not hasattr(env, "_lights"):
        env._lights = {}
        env._until = {}
        env._faults = []
    now = float(env.world.current_time)

    def flash(name, active, color, idle=(.01, .01, .01)):
        if active:
            env._until[name] = now + 1.
        signal(env, name, color if now < env._until.get(name, 0.) else idle)

    signal(env, "Lamp", (.05, 3., .28) if r["lamp"] else (0., .03, .01))
    flash("Grip", loads["skirt_squeeze"] >= 15., (.02, 2.7, 4.))
    for n in ("left", "right"):
        # Warn on the first elevated reading, before a sustained overload.
        flash("Tab"+n, loads["barb_"+n] >= 7. or loads["cheek_"+n] >= 1.1 or loads["pilot_"+n] >= 3.
              or max(loads["sleeve_"+n+"_bend"], loads["sleeve_"+n+"_tip"]) >= 3.,
              (4., 2.7, .01), (.01, .08, .02))

    for i,n in enumerate(("left","right")):
        flash("Flex"+n, r["clip_flex_mm"][i] >= .35 or loads["clip_"+n] >= .9,
              (2.,.12,3.5), (.02,.01,.03))

    # Visible telltales for otherwise hard-to-see faults. These measure
    # contact and fit only, independently of the order of the work.
    patch = touch[2] > .05 or min(touch[:2]) > .05
    loose = any(max(abs(dx), abs(dy)) > .85 or abs(h) > .65 for dx,dy,h in r["skirt"])
    env._faults = (env._faults + [(patch, loose)])[-3:]
    flash("Patch", sum(p for p,s in env._faults) >= 2, (3., .02, 3.))
    flash("Seat", sum(s for p,s in env._faults) >= 2, (4., .02, .01))
    return dict(r, loads=loads, dot_contact=touch, off_radius_mm=off_radius,
                off_height_mm=off_height, nearest_dot=nearest)


def privileged_observation(env):
    sp = env.spec
    objs = {n: {k: np.round(v, 6).tolist() for k,v in env.part_state(n).items() if k in ("pos", "quat_wxyz")} for n in (*POSTS, "cap", "wire")}
    readings = state(env)
    overlap = readings.pop("overlap")
    del readings["tip_height"], readings["clip_flex_mm"]
    if abs(readings["skirt"][1][2]) < 8 and abs(readings["skirt"][1][1]) < 20:
        # No line of sight to the axle registration under the fitted cap.
        del objs["wire"]
    else:
        readings["clip_warning"] = [getattr(env, "_lights", {}).get("Flex"+n) == (2.,.12,3.5)
                                    for n in ("left", "right")]
        readings["bands_covered"] = [v >= 1.95 for v in overlap]
    return {"objects": objs, "fixtures": {"datum": sp["origin"], "cradle": sp["cradle"],
            "cap_size_m": [.132, .020, .0105], "post_x_m": [-.048, 0., .048],
            "readings_mm": readings, "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
            "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def CAMERAS(spec):
    # Fixed cameras use a 20.955 mm sensor. Offset both overhead eyes from the
    # vertical so the camera's world-up direction defines an image orientation.
    return {"overview": (MAIN_CAM[0], MAIN_CAM[1], 24.),
            "deck": ((.44,.026,1.12), (.44,.065,.84), 23.),
            "rear": ((.44,.205,.826), (.44,.065,.833), 15.),
            "left_window": ((.392,.161,.824), (.392,.071,.833), 26.),
            "right_window": ((.488,.161,.824), (.488,.071,.833), 26.),
            "front": ((.44,-.082,.839), (.44,.065,.839), 17.),
            "cradle": ((.44,-.124,1.05), (.44,-.09,.816), 23.)}

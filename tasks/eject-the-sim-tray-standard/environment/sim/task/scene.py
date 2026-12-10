"""Scene module of the RoboDIY Exam task eject-the-sim-tray.

Eject the SIM tray from the phone held upright in the service clamp, pull it out and put it in the parts dish.

An electronics service cell in a warehouse bay (the ESD bench of the reset, chip and memory-card tasks). A phone
(150 x 8.5 x 72 mm) stands on its long edge in a service clamp on the bench (it does not move). In its top edge sits
the SIM tray (16 x 3.6 mm face, 27 mm deep), flush with the edge, in a pocket 0.5 mm wider on every side. 2 mm past the
tray's end is the eject hole: a mouth 6 x 5 mm and 1.2 mm deep over a 4 x 3 mm channel; 4 mm down the channel sits
the eject button. Pushed to a click (0.8-1.6 mm in, hidden; 0.4 mm past it a hard stop), the latch lets the tray go and
a spring pops it 4 mm out of the edge; pulled further, it slides out of its pocket freely. The stock fingertips (9 mm
thick) do not enter the eject hole, and nothing of the flush tray can be gripped.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
can touch is a real PhysX collider (the phone's frame around the pocket and the hole's channel, the clamp, the tray, the
eject button, the parts dish); the bay is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/): the eject button is the link of a fixed-base articulation
/Mech/ButtonArt: a vertical prismatic slide (from its rest to the hard stop) with a linear spring drive (5000 N/m,
preloaded about 1 N up; about 5-9 N at the click), its collisions with the phone filtered out (the slide alone guides
it). The tray: the latch = a D6 joint world -> tray with every axis locked (enabled at the start); the eject spring =
a D6 joint world -> tray, sideways and rotations locked, a linear spring drive along z (600 N/m, at rest 4 mm out),
disabled at the start. Once the button has been pushed to the click depth, the runtime hook switches the latch off and
the spring on (the tray pops out); once the tray is pulled 5 mm out it switches the spring off (the tray is free).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "eject-the-sim-tray"
TITLE = "Eject the SIM tray"
GOAL = "Eject the SIM tray from the phone in the service clamp, pull it out and put it in the parts dish."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 41000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · eject button and tray = declared spring slide, latch and spring (the click depth is hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how deep the eject button's click is."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.30), (0.46, -0.03, 0.84), 30.0)
PIP_OFF = (-0.10, -0.12, 0.06)
PIP_FOCAL = 55.0
BART = ROOT + "/Mech/ButtonArt"
PARTS = {"tray": ROOT + "/Tray", "button": BART + "/Button"}
SEALABLE = {"tray": True, "button": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_J = BART + "/ButtonSlide"
LATCH_J = ROOT + "/Mech/TrayLatch"
SPRING_J = ROOT + "/Mech/TraySpring"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

PHONE = (0.0085, 0.150, 0.072)                # thick (its local x), long (y), tall (z)
STAND_T = 0.008                               # the clamp's base plate: the phone stands on it
SEC = 0.030                                   # the phone's top section, built round the pocket and the hole
TRAY = (0.0036, 0.016, 0.027)                 # the tray: thick (x), long (y), deep (z)
TY = -0.030                                   # the tray's centre along the phone (its local y)
POCKET = (0.0046, 0.017, 0.0285)              # the tray's pocket: 0.5 mm clear on every side, 1.5 mm under it
HY = TY + POCKET[1] / 2 + 0.002 + 0.002       # the eject hole's centre along the phone: 2 mm of frame past the pocket
MOUTH = (0.005, 0.006, 0.0012)                # the hole's mouth: x, y, depth
CHAN = (0.003, 0.004, 0.0125)                 # the hole's channel: x, y, depth from the edge
BTN = (0.0016, 0.003, 0.006)                  # the eject button: x, y, height; its top 4 mm below the edge
BTN_D = 0.004
BTN_K, BTN_PRE = 5000.0, 0.0003               # N/m; the drive's target 0.3 mm above the rest (about 1.5 N up)
BTN_MASS, BTN_I = 0.05, 1e-5
STOP_PAST = 0.0004                            # the hard stop past the click
TRAY_MASS, TRAY_I = 0.03, 5e-6                # raised for solver stability
POP, SPRING_K = 0.004, 600.0                  # the tray pops 4 mm out; the eject spring
FREE_AT = 0.005                               # pulled this far out, the eject spring lets go
DISH_IN, DISH_WALL, DISH_H, DISH_FLOOR = (0.070, 0.050), 0.004, 0.014, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _w(spec, x, y, z):
    """The phone's local frame (origin: the middle of its top edge; x across its thickness, y along it, z up) -> world."""
    p = spec["phone"]; dx, dy = _rot(p["yaw_deg"], x, y)
    return [p["edge_center_xy"][0] + dx, p["edge_center_xy"][1] + dy, p["top_z"] + z]


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    px, py, pyaw = 0.50 + j(0.015), 0.06 + j(0.025), j(8.0)
    click = float(rng.uniform(0.0008, 0.0016))   # hidden
    dx, dy = 0.42 + j(0.015), -0.16 + j(0.015)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + STAND_T + PHONE[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": top + 0.05,
        "phone": {"edge_center_xy": r5([px, py]), "yaw_deg": round(pyaw, 3), "size": list(PHONE), "top_z": round(top, 5)},
        "button": {"click_in_m": round(click, 5), "hard_stop_in_m": round(click + STOP_PAST, 5), "depth_m": BTN_D},
        "dish": {"center_xy": r5([dx, dy]), "inner": list(DISH_IN), "floor_z": round(BT + DISH_FLOOR, 5), "rim_z": round(BT + DISH_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["button.click_in_m (how far the eject button must go in before it clicks)"],
    }
    spec["tray"] = {"flush_center": r5(_w(spec, 0.0, TY, -TRAY[2] / 2)), "size": list(TRAY), "mass": TRAY_MASS}
    spec["hole"] = {"center_xyz": r5(_w(spec, 0.0, HY, 0.0)), "mouth": list(MOUTH), "channel": list(CHAN)}
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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


# --------------------------------------------------------------------------------------------------- the task parts
def _phone_boxes():
    """The phone's colliders in its local frame (x0, x1, y0, y1, z0, z1): the body below the top section, and the top
    section built round the tray's pocket and the eject hole (mouth over channel)."""
    X0, X1 = -PHONE[0] / 2, PHONE[0] / 2; Y0, Y1 = -PHONE[1] / 2, PHONE[1] / 2; Z0 = -SEC
    px, py, pd = POCKET[0] / 2, POCKET[1] / 2, POCKET[2]
    mx, my, md = MOUTH[0] / 2, MOUTH[1] / 2, MOUTH[2]
    cx, cy, cd = CHAN[0] / 2, CHAN[1] / 2, CHAN[2]
    b = [("Body", X0, X1, Y0, Y1, -PHONE[2], Z0),
         ("EndA", X0, X1, Y0, TY - py, Z0, 0.0),
         ("PocketA", X0, -px, TY - py, TY + py, Z0, 0.0), ("PocketB", px, X1, TY - py, TY + py, Z0, 0.0),
         ("PocketFloor", -px, px, TY - py, TY + py, Z0, -pd),
         ("Wall", X0, X1, TY + py, HY - my, Z0, 0.0)]
    for k, (y0, y1) in enumerate(((HY - my, HY - cy), (HY + cy, HY + my))):        # the mouth's two ends
        b += [(f"MouthEnd{k}A", X0, -mx, y0, y1, Z0, 0.0), (f"MouthEnd{k}B", mx, X1, y0, y1, Z0, 0.0),
              (f"MouthEnd{k}C", -mx, mx, y0, y1, Z0, -md)]
    b += [("ChanA", X0, -mx, HY - cy, HY + cy, Z0, 0.0), ("ChanB", mx, X1, HY - cy, HY + cy, Z0, 0.0),
          ("ChanC", -mx, -cx, HY - cy, HY + cy, Z0, -md), ("ChanD", cx, mx, HY - cy, HY + cy, Z0, -md),
          ("ChanFloor", -cx, cx, HY - cy, HY + cy, Z0, -cd),
          ("EndB", X0, X1, HY + my, Y1, Z0, 0.0)]
    return b


def add_task(A, spec):
    ph = spec["phone"]; yaw = ph["yaw_deg"]; top = ph["top_z"]; st = A.stage
    frame = A.mat("PhoneFrame", (.20, .21, .23), .35, .85)
    glass = A.mat("PhoneGlass", (.01, .01, .015), .08, .1)
    back = A.mat("PhoneBack", (.42, .52, .60), .3, .2)
    black = A.mat("HoleBlack", (.015, .015, .02), .6)
    silver = A.mat("TraySilver", (.72, .73, .75), .25, .95)
    pm = A.pmat("phone_frame", .3, .25)
    P = ROOT + "/Phone"
    A.xform(P, (ph["edge_center_xy"][0], ph["edge_center_xy"][1], top), yaw)
    for nm_, x0, x1, y0, y1, z0, z1 in _phone_boxes():
        c, sz = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0)
        A.box(P + "/" + nm_, c, sz, frame, .0002)
        A.collider_box(P + "/Col" + nm_, c, sz, pm, .0002)
    # the screen and the back (visual), the pocket's and the hole's dark insides
    A.box(P + "/Screen", (-PHONE[0] / 2 - 0.0002, 0.0, -PHONE[2] / 2), (0.0004, PHONE[1] - 0.006, PHONE[2] - 0.006), glass, .0001)
    A.box(P + "/Back", (PHONE[0] / 2 + 0.0002, 0.0, -PHONE[2] / 2), (0.0004, PHONE[1] - 0.004, PHONE[2] - 0.004), back, .0001)
    A.box(P + "/Camera", (PHONE[0] / 2 + 0.0012, 0.055, -0.014), (0.002, 0.024, 0.024), A.mat("CamBump", (.25, .27, .30), .3, .7), .0004)
    A.box(P + "/PocketFloorDark", (0.0, TY, -POCKET[2] + 0.00005), (POCKET[0], POCKET[1], 0.0001), black, .00003)
    A.box(P + "/ChanFloorDark", (0.0, HY, -CHAN[2] + 0.00005), (CHAN[0], CHAN[1], 0.0001), black, .00003)
    for nm_, xx in (("ChanWallA", -CHAN[0] / 2 + 0.00005), ("ChanWallB", CHAN[0] / 2 - 0.00005)):
        A.box(P + "/" + nm_, (xx, HY, -(MOUTH[2] + CHAN[2]) / 2), (0.0001, CHAN[1], CHAN[2] - MOUTH[2]), black, .00003)
    # the service clamp: a base plate and two padded cheeks (static)
    clamp = A.mat("ClampAlu", (.55, .57, .60), .35, .85); pad = A.mat("ClampPad", (.10, .10, .11), .8)
    C = ROOT + "/Clamp"; zb = -PHONE[2]
    A.xform(C, (ph["edge_center_xy"][0], ph["edge_center_xy"][1], top), yaw)
    for nm_, c, sz, m in (("Base", (0.0, 0.0, zb - STAND_T / 2), (0.050, 0.180, STAND_T), clamp),
                          ("CheekA", (-PHONE[0] / 2 - 0.006, 0.0, zb + 0.012), (0.012, 0.120, 0.024), clamp),
                          ("CheekB", (PHONE[0] / 2 + 0.006, 0.0, zb + 0.012), (0.012, 0.120, 0.024), clamp)):
        A.box(C + "/" + nm_, c, sz, m, .001)
        A.collider_box(C + "/Col" + nm_, c, sz, A.pmat("clamp_alu", .4, .3), .0005)
    for nm_, xx in (("PadA", -PHONE[0] / 2 - 0.0002), ("PadB", PHONE[0] / 2 + 0.0002)):
        A.box(C + "/" + nm_, (xx, 0.0, zb + 0.012), (0.0004, 0.118, 0.022), pad, .0001)
    # the parts dish (static): a floor and four walls
    d = spec["dish"]; D = ROOT + "/Dish"; IX, IY = DISH_IN; W = DISH_WALL
    dish = A.mat("DishBlue", (.10, .30, .62), .45); pmd = A.pmat("dish_pp", .5, .4)
    A.xform(D, (d["center_xy"][0], d["center_xy"][1], BT), 0.0)
    for nm_, c, sz in (("Floor", (0, 0, DISH_FLOOR / 2), (IX + 2 * W, IY + 2 * W, DISH_FLOOR)),
                       ("WallXm", (-(IX + W) / 2, 0, DISH_H / 2), (W, IY + 2 * W, DISH_H)),
                       ("WallXp", ((IX + W) / 2, 0, DISH_H / 2), (W, IY + 2 * W, DISH_H)),
                       ("WallYm", (0, -(IY + W) / 2, DISH_H / 2), (IX, W, DISH_H)),
                       ("WallYp", (0, (IY + W) / 2, DISH_H / 2), (IX, W, DISH_H))):
        A.box(D + "/" + nm_, c, sz, dish, .001)
        A.collider_box(D + "/Col" + nm_, c, sz, pmd, .001)
    # the tray: a free rigid body, flush in its pocket (held by the declared latch)
    t = spec["tray"]; fx_, fy_, fz_ = t["flush_center"]
    prim = S._rigid(A, PARTS["tray"], (fx_, fy_, fz_), yaw, t["mass"])
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(TRAY_I, TRAY_I, TRAY_I))
    A.box(PARTS["tray"] + "/Body", (0, 0, -0.001), (TRAY[0] - 0.0004, TRAY[1] - 0.0004, TRAY[2] - 0.002), A.mat("TrayBed", (.05, .05, .06), .5), .0002)
    A.box(PARTS["tray"] + "/Face", (0, 0, TRAY[2] / 2 - 0.001), (TRAY[0], TRAY[1], 0.002), silver, .0003)
    A.box(PARTS["tray"] + "/Card", (TRAY[0] / 2 - 0.0002, 0.0, 0.0), (0.0002, 0.0088, 0.0123), A.mat("SimGold", (.85, .68, .25), .25, .95), .00005)
    A.collider_box(PARTS["tray"] + "/Col", (0, 0, 0), TRAY, A.pmat("tray_steel", .45, .4), .0002)
    # the eject button: the link of a fixed-base articulation (base fixed to the world at the button's rest pose ->
    # prismatic slide along z with the spring drive); the slide alone guides it
    pos, rot = _btn_frame(spec)
    art = UsdGeom.Xform.Define(st, BART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(BART + "/Base", (float(pos[0]), float(pos[1]), float(pos[2])), yaw).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, BART + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([BART + "/Base"])
    fj.CreateLocalPos0Attr().Set(pos); fj.CreateLocalRot0Attr().Set(rot)
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    bp = S._rigid(A, PARTS["button"], (float(pos[0]), float(pos[1]), float(pos[2])), yaw, BTN_MASS)
    UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(BTN_I, BTN_I, BTN_I))
    A.box(BART + "/Button/Body", (0, 0, 0), BTN, A.mat("ButtonSteel", (.55, .56, .58), .3, .9), .0001)
    A.collider_box(BART + "/Button/Col", (0, 0, 0), BTN, A.pmat("button_steel", .4, .35), .0002)
    UsdPhysics.FilteredPairsAPI.Apply(bp).CreateFilteredPairsRel().SetTargets(
        [Sdf.Path(P + "/Col" + b[0]) for b in _phone_boxes()])
    js = UsdPhysics.PrismaticJoint.Define(st, SLIDE_J)
    js.CreateBody0Rel().SetTargets([BART + "/Base"]); js.CreateBody1Rel().SetTargets([BART + "/Button"])
    js.CreateAxisAttr("Z"); js.CreateCollisionEnabledAttr(False)
    js.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    js.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    js.CreateLowerLimitAttr(float(-spec["button"]["hard_stop_in_m"])); js.CreateUpperLimitAttr(0.0)
    dx = UsdPhysics.DriveAPI.Apply(js.GetPrim(), "linear")
    dx.CreateTypeAttr("force"); dx.CreateStiffnessAttr(BTN_K); dx.CreateDampingAttr(30.0)
    dx.CreateTargetPositionAttr(BTN_PRE)
    return {"phone": P, "tray": PARTS["tray"], "button": BART + "/Button", "dish": D}


def _btn_frame(spec):
    """The button's slide frame in the world: at the button's centre at rest (its top 4 mm below the edge); z up."""
    c = _w(spec, 0.0, HY, -BTN_D - BTN[2] / 2)
    yaw = math.radians(spec["phone"]["yaw_deg"])
    return Gf.Vec3f(*[float(v) for v in c]), Gf.Quatf(float(math.cos(yaw / 2)), 0.0, 0.0, float(math.sin(yaw / 2)))


def _tray_frame(spec):
    c = spec["tray"]["flush_center"]; yaw = math.radians(spec["phone"]["yaw_deg"])
    return Gf.Vec3f(*[float(v) for v in c]), Gf.Quatf(float(math.cos(yaw / 2)), 0.0, 0.0, float(math.sin(yaw / 2)))


def post_build(H, spec):
    """Declared mechanisms on the tray (the button's slide is the articulation's joint, built with it): the latch, a D6
    joint world -> tray with every axis locked (enabled at the start), and the eject spring, a D6 joint world -> tray with
    its sideways axes and rotations locked and a spring drive along z to 4 mm out (disabled at the start); the runtime
    hook switches them."""
    stage = H["stage"]
    pos, rot = _tray_frame(spec)
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    for path, enabled in ((LATCH_J, True), (SPRING_J, False)):
        k = UsdPhysics.Joint.Define(stage, path)
        k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["tray"])])
        kp = k.GetPrim()
        for ax in ("transX", "transY") + (("transZ",) if path == LATCH_J else ()):
            la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0)
        for ax in ("rotX", "rotY", "rotZ"):                            # low > high: the axis is locked
            la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
        if path == SPRING_J:
            dr = UsdPhysics.DriveAPI.Apply(kp, "transZ")
            dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(SPRING_K); dr.CreateDampingAttr(4.0)
            dr.CreateTargetPositionAttr(float(POP + TRAY_MASS * 9.81 / SPRING_K))
        PhysxSchema.PhysxJointAPI.Apply(kp)
        k.CreateLocalPos0Attr(pos); k.CreateLocalRot0Attr(rot)
        k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(enabled)
    return {"button_slide": SLIDE_J, "tray_latch": LATCH_J, "tray_spring": SPRING_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/ButtonArt/Button" in p: return "eject_button"
    if "/Phone" in p: return "phone"
    if "/Clamp" in p: return "clamp"
    if "/Dish" in p: return "dish"
    if "/Bench/" in p: return "bench_mat"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tray_geom(spec, st):
    """The tray's top above flush (mm), and in the dish's frame: its centre's x/y (mm) and its lowest corner above the
    dish's floor (mm)."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    out = 1000.0 * (p[2] - spec["tray"]["flush_center"][2])
    h = np.array(TRAY) / 2
    low = min(float((p + R @ (h * np.array([sx, sy, sz])))[2]) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1))
    d = spec["dish"]
    return out, 1000.0 * (p[0] - d["center_xy"][0]), 1000.0 * (p[1] - d["center_xy"][1]), 1000.0 * (low - d["floor_z"])


def _btn_in_mm(env):
    """How far the eject button is in from its rest (mm), from its pose."""
    rest, _ = _btn_frame(env.spec)
    return 1000.0 * (float(rest[2]) - float(env.part_state("button")["pos"][2]))


def _set(env, path, on):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))


def extra_state(env):
    """30 Hz: button_in_mm (the eject button in from its rest), tray_out_mm (the tray's top above the edge), tray_ejected
    (the button reached the click: latch off, eject spring on), tray_free (pulled 5 mm out: the spring off), dish_dx_mm /
    dish_dy_mm (the tray's centre from the dish's middle), tray_low_mm (its lowest corner above the dish's floor)."""
    st = getattr(env, "_sd", None)
    if st is None:
        st = env._sd = {"ejected": False, "free": False, "max_btn": 0.0, "changes": []}
    b = _btn_in_mm(env); sp = env.spec
    st["max_btn"] = max(st["max_btn"], b)
    out, ddx, ddy, low = tray_geom(sp, env.part_state("tray"))
    tnow = round(float(env.world.current_time), 4)
    if not st["ejected"] and b >= sp["button"]["click_in_m"] * 1000.0:
        _set(env, LATCH_J, False); _set(env, SPRING_J, True)
        st["ejected"] = True
        st["changes"] += [{"joint": LATCH_J, "change": "jointEnabled -> False (the button clicked)", "t": tnow, "button_in_mm": round(b, 3)},
                          {"joint": SPRING_J, "change": "jointEnabled -> True (the tray pops out)", "t": tnow}]
        env.event("tray_ejected", button_in_mm=round(b, 2), label="the button clicked: the tray pops out")
    if st["ejected"] and not st["free"] and out >= FREE_AT * 1000.0:
        _set(env, SPRING_J, False)
        st["free"] = True
        st["changes"].append({"joint": SPRING_J, "change": "jointEnabled -> False (the tray pulled 5 mm out)", "t": tnow, "tray_out_mm": round(out, 2)})
        env.event("tray_free", tray_out_mm=round(out, 2), label="declared: pulled 5 mm out, the tray slides out freely")
    return {"button_in_mm": round(b, 3), "tray_out_mm": round(out, 2), "tray_ejected": bool(st["ejected"]),
            "tray_free": bool(st["free"]), "dish_dx_mm": round(ddx, 2), "dish_dy_mm": round(ddy, 2), "tray_low_mm": round(low, 2)}


def audit_extra(env):
    st = getattr(env, "_sd", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the button's slide (spring drive, hard stop past the click) is an articulation joint; the tray's latch and "
                    "eject spring are D6 joints world -> tray, switched by the runtime hook: latch off and spring on once "
                    "the button reaches the click, spring off once the tray is 5 mm out. No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_sd", None) or {}
        out = tray_geom(env.spec, env.part_state("tray"))[0]
        return (f"Measured: eject button {_btn_in_mm(env):.2f} mm in · tray {out:+.1f} mm out · "
                f"{'FREE' if st.get('free') else ('EJECTED' if st.get('ejected') else 'latched')}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; ph = sp["phone"]; h = sp["hole"]; d = sp["dish"]
    s = env.part_state("tray"); ss = getattr(env, "_sd", None) or {}
    out, ddx, ddy, low = tray_geom(sp, s)
    objs = {"tray": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "size_m": list(TRAY),
                     "mass_kg": TRAY_MASS, "out_m": round(out / 1000.0, 5),
                     "note": "pos = the tray's centre; size = thick (the phone's x), long (along the phone), deep; out_m = its top "
                             "above the phone's edge (0 = flush; about 0.004 once ejected)"}}
    fx = {"phone": {"edge_center_xy": ph["edge_center_xy"], "yaw_deg": ph["yaw_deg"], "size_m": list(PHONE), "top_z": ph["top_z"],
                    "note": "stands on its long edge in a service clamp (static); its local x across its thickness, y along "
                            "it; the tray's middle is 30 mm from the edge's middle toward local -y, the eject hole's 17 mm "
                            "toward local -y"},
          "tray_pocket": {"center_xyz": [round(v, 5) for v in _w(sp, 0.0, TY, 0.0)], "size_m": list(POCKET[:2]), "depth_m": POCKET[2]},
          "eject_hole": {"center_xyz": h["center_xyz"], "mouth_m": list(MOUTH), "channel_m": list(CHAN), "button_depth_m": BTN_D,
                         "note": "mouth 5 (x) x 6 (y) mm, 1.2 mm deep, over a 3 x 4 mm channel; the eject button's top 4 mm "
                                 "below the edge; how far it must go in to click is not reported; a hard stop 0.4 mm past "
                                 "the click"},
          "dish": {"center_xy": d["center_xy"], "inner_m": list(DISH_IN), "floor_z": d["floor_z"], "rim_z": d["rim_z"]},
          "state": {"ejected": bool(ss.get("ejected", False)), "free": bool(ss.get("free", False)),
                    "button_in_m": round(_btn_in_mm(env) / 1000.0, 5)},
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
    return {
        "overview": MAIN_CAM,
        "clamp": ((0.34, -0.20, BT + 0.30), (0.50, 0.05, BT + 0.07), 28.0),     # from the robot's side, onto the phone
        "edge": ((0.40, -0.10, BT + 0.20), (0.49, 0.03, BT + 0.08), 50.0),     # close, onto the tray and the eject hole
    }

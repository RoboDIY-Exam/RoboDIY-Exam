"""Scene module of the RoboDIY Exam task stir-bar-from-graduated-cylinder: take a magnetic stir bar out of a tall, narrow
glass graduated cylinder and put it on a tray.

Coordinates: metres, Z up, robot base on the lab bench (top z = 0.90). The graduated cylinder is clamped in a retort
stand (static colliders); the stir bar is the only dynamic part. The room, the fume hood, the shelves and the glassware
props are visual only. No declared mechanism.
"""
import math

import numpy as np
from pxr import PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "stir-bar-from-graduated-cylinder"
TITLE = "Stir bar from a graduated cylinder"
GOAL = "Take the magnetic stir bar out of the graduated cylinder and put it on the tray."
LEVEL = "easy"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · cylinder clamped in its stand · glass contact force measured"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The cylinder's bore and depth change from scene to scene."
BENCH_Z = 0.90
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.38, -0.80, 1.40), (0.32, 0.04, 1.06), 25.0)
PIP_OFF = (0.16, -0.20, 0.10)
PIP_FOCAL = 38.0
PARTS = {"bar": ROOT + "/StirBar"}
SEALABLE = {"bar": False}
DECLARED_JOINTS = []
IK_SMOOTH = True        # long printed tools: a 0.18 rad IK null-space jump swung 228 mm tweezers into the glass (measured)
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
WALL_T = 0.0016
FOOT_H = 0.018


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the cylinder's bore (22-28 mm) and depth (170-205 mm) and place, the bar's length
    (16-22 mm) and yaw, the tray's place."""
    rng = np.random.default_rng(3000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    D = float(rng.uniform(0.022, 0.028)); H = float(rng.uniform(0.170, 0.205))
    L = float(rng.uniform(0.016, min(0.022, D - 0.005)))
    cyl = [0.44 + j(0.015), 0.10 + j(0.015)]
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
        "clear_top_z": BENCH_Z + FOOT_H + H + 0.02,
        "cylinder": {"center_xy": cyl, "inner_d": D, "wall": WALL_T, "height": H, "foot_h": FOOT_H, "bottom_z": BENCH_Z + FOOT_H,
                     "rim_z": BENCH_Z + FOOT_H + H, "mu": 0.5},
        "bar": {"length": L, "d": 0.007, "mass": 0.004 + 0.1 * L, "mu": 0.10, "yaw_deg": float(rng.uniform(0, 180))},
        "tray": {"center_xy": [0.30 + j(0.015), -0.24 + j(0.015)], "inner": [0.160, 0.110], "lip": 0.012, "floor_t": 0.003},
        "station": {"center_xy": [0.04, 0.58], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.34},
        "limits": {"glass_force_N": 25.0},
        "hidden": [],
    }
    spec["derived"] = {"tray_floor_z": BENCH_Z + spec["tray"]["floor_t"]}
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BENCH_Z, BENCH_Z + 0.85]}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _polyprism(A, path, poly, z0, z1, mat, pm=None, offset=.0004):
    h = A.hull(path, [[p[0], p[1], z] for z in (z0, z1) for p in poly], mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    return h


def add_backdrop(A, spec):
    """Visual-only teaching lab: white walls, grey vinyl floor, fume hood, wall shelf with reagent bottles, sink, windows."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("VinylFloor", (.58, .60, .60), .5), .001, 2.0)
    wall = S.textured(A, "LabWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(1.04, 1.04, 1.05))
    X0 = -1.15
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.4, 1.35, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/Splash", (X0 + 0.005, 0.0, 1.05), (0.01, 4.0, 0.30), A.mat("Tile", (.85, .87, .88), .25), .001)
    # fume hood against the side wall
    hood = A.mat("HoodBeige", (.80, .78, .72), .5, .1); glass = A.mat("HoodGlass", (.6, .7, .75), .05, .0, opacity=0.25)
    hx, hy = -0.35, 1.05
    A.box(P + "/Hood/Body", (hx, hy, 1.45), (1.2, 0.5, 1.5), hood, .01)
    A.box(P + "/Hood/Sash", (hx, hy - 0.256, 1.35), (1.05, 0.01, 0.6), glass, .002)
    A.box(P + "/Hood/Base", (hx, hy, 0.38), (1.2, 0.55, 0.76), A.mat("CabinetGrey", (.55, .57, .58), .5, .2), .006)
    A.box(P + "/Hood/Light", (hx, hy - 0.05, 2.15), (0.9, 0.2, 0.02), A.mat("HoodGlow", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.)), .002)
    # wall shelf with reagent bottles (own geometry) and windows
    A.box(P + "/Shelf", (X0 + 0.15, -0.2, 1.55), (0.28, 1.6, 0.025), A.mat("ShelfWhite", (.92, .92, .92), .4), .003)
    amber = A.mat("AmberGlass", (.45, .22, .05), .08, 0, opacity=0.8); hdpe = A.mat("HDPEWhite", (.93, .93, .90), .5)
    capk = A.mat("BottleCap", (.08, .08, .09), .45)
    for k, (y, mat, r, h) in enumerate([(-0.70, amber, 0.032, 0.16), (-0.45, amber, 0.026, 0.13), (-0.15, hdpe, 0.035, 0.18), (0.15, hdpe, 0.028, 0.14)]):
        A.prism(P + f"/Bottle{k}/Body", (X0 + 0.15, y, 1.5625 + h / 2), r, h, mat, 28)
        A.prism(P + f"/Bottle{k}/Cap", (X0 + 0.15, y, 1.5625 + h + 0.012), r * 0.45, 0.024, capk, 20)
    A.prism(P + "/Jug/Body", (X0 + 0.25, -1.05, 0.15), 0.09, 0.30, hdpe, 32)
    A.prism(P + "/Jug/Cap", (X0 + 0.25, -1.05, 0.32), 0.03, 0.04, A.mat("JugCapBlue", (.1, .25, .6), .45), 20)
    for k, y in enumerate((-1.3, -0.4)):
        A.box(P + f"/Window{k}", (X0 + 0.003, y, 2.05), (0.006, 0.7, 0.8), A.mat("WindowSky", (.75, .85, .95), .1, 0, emissive=(2.2, 2.6, 3.0)), .002)
    lamp = A.mat("PanelGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.3, 0.9):
        A.box(P + f"/Panel{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.05), (0.6, 1.2, 0.03), lamp, .003)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("VinylFloor", (.58, .60, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # lab bench: black phenolic top, white cabinets
    top = A.mat("PhenolicBlack", (.04, .045, .05), .35, .05); cab = A.mat("LabCabinet", (.90, .90, .88), .5)
    x0, x1, y0, y1 = -0.35, 0.85, -0.55, 0.45
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.0125), (x1 - x0, y1 - y0, 0.025), top, .002, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.0125), (x1 - x0, y1 - y0, 0.025), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinet", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.025) / 2), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.025), cab, .006)
    for k in range(4):
        A.box(ROOT + f"/Bench/Door{k}", (x1 - 0.019, y0 + 0.13 + k * 0.245, 0.45), (0.004, 0.235, 0.78), cab, .002)
        A.box(ROOT + f"/Bench/Handle{k}", (x1 - 0.012, y0 + 0.13 + k * 0.245 + 0.09, 0.62), (0.01, 0.012, 0.10), A.mat("HandleSteel", (.7, .7, .72), .2, 1.), .002)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserGrey", (.3, .32, .34), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.88, .88, .86), stripe=(.85, .15, .15), cabinet=True)
    info["cylinder"] = add_cylinder(A, spec)
    info["tray"] = add_tray(A, spec)
    info["bar"] = add_bar(A, spec)
    info["props"] = add_lab_props(A, spec)
    return info


def add_cylinder(A, spec):
    """Glass graduated cylinder (static) on a hex foot, held by a retort-stand clamp; ring of convex wall segments."""
    c = spec["cylinder"]; cx, cy = c["center_xy"]; r = c["inner_d"] / 2; z0 = c["bottom_z"]; z1 = c["rim_z"]
    P = ROOT + "/Cylinder"; A.xform(P, (cx, cy, 0.0))
    glass = A.mat("Glass", (.86, .92, .95), .03, .0, opacity=0.22)
    blue = A.mat("FootBlue", (.10, .35, .75), .4)
    pm = A.pmat("glass", c["mu"], c["mu"] - .1)
    S.ring_colliders(A, P + "/Wall", (0, 0), r, r + c["wall"], z0, z1, pm, n=40, visual_mat=glass)
    _polyprism(A, P + "/Bottom", _poly(r + c["wall"], 40), z0 - 0.004, z0, glass, pm)
    _polyprism(A, P + "/Spout", _poly(r + c["wall"] + 0.0015, 40), z1 - 0.003, z1, glass)          # rim bead (visual)
    _polyprism(A, P + "/Foot", _poly(0.040, 6, math.pi / 6), BENCH_Z, z0 - 0.004, blue, pm)
    white = A.mat("Graduation", (.97, .97, .97), .4)
    n = 10
    for k in range(1, n):
        z = z0 + (z1 - z0) * k / n * 0.92
        w = 0.010 if k % 5 == 0 else 0.006
        A.box(P + f"/Mark{k}", (0.0, -(r + c["wall"] + 0.0002), z), (w, 0.0003, 0.0008), white, .00005)
    # retort stand: base plate, rod, boss clamp + clamp jaws (visual; the clamp holds the cylinder)
    steel = A.mat("StandSteel", (.6, .62, .64), .25, 1.); black = A.mat("StandBlack", (.05, .05, .06), .5)
    A.box(P + "/Stand/Base", (0.10, 0.0, BENCH_Z + 0.006), (0.14, 0.09, 0.012), black, .003)
    A.prism(P + "/Stand/Rod", (0.12, 0.0, BENCH_Z + 0.012 + 0.20), 0.006, 0.40, steel, 20)
    zc = z0 + 0.62 * (z1 - z0)
    A.box(P + "/Stand/Boss", (0.12, 0.0, zc), (0.024, 0.024, 0.03), black, .003)
    A.prism(P + "/Stand/Arm", (0.12 - (0.12 - r - 0.012) / 2, 0.0, zc), 0.004, 0.12 - r - 0.012, steel, 16, axis="X")
    for s_ in (-1, 1):
        A.box(P + f"/Stand/Jaw{s_}", (r + 0.008, s_ * (r * 0.6), zc), (0.010, 0.006, 0.022), A.mat("CorkPad", (.55, .4, .25), .9), .002)
    return {"path": P, "inner_d": c["inner_d"], "height": c["height"]}


def add_tray(A, spec):
    t = spec["tray"]; tx, ty = t["center_xy"]; ix, iy = t["inner"]; lip = t["lip"]; ft = t["floor_t"]; w = 0.004
    P = ROOT + "/Tray"; white = A.mat("TrayWhite", (.93, .94, .95), .35); pm = A.pmat("tray", .5, .45)
    for n, (c, sz) in {"Floor": ((tx, ty, BENCH_Z + ft / 2), (ix + 2 * w, iy + 2 * w, ft)),
                       "WallXn": ((tx - ix / 2 - w / 2, ty, BENCH_Z + lip / 2), (w, iy + 2 * w, lip)),
                       "WallXp": ((tx + ix / 2 + w / 2, ty, BENCH_Z + lip / 2), (w, iy + 2 * w, lip)),
                       "WallYn": ((tx, ty - iy / 2 - w / 2, BENCH_Z + lip / 2), (ix, w, lip)),
                       "WallYp": ((tx, ty + iy / 2 + w / 2, BENCH_Z + lip / 2), (ix, w, lip))}.items():
        A.box(P + "/" + n, c, sz, white, .0015); A.collider_box(P + "/" + n + "Col", c, sz, pm, .0005)
    return {"path": P}


def add_bar(A, spec):
    b = spec["bar"]; c = spec["cylinder"]; cx, cy = c["center_xy"]; L, d = b["length"], b["d"]
    PB = PARTS["bar"]
    S._rigid(A, PB, (cx, cy, c["bottom_z"] + d / 2 + 0.0002), b["yaw_deg"], b["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateEnableSpeculativeCCDAttr(True)
    n = 8; pts = []
    for x, rr in [(-L / 2, d / 2 * 0.55), (-L / 2 + d * 0.35, d / 2), (L / 2 - d * 0.35, d / 2), (L / 2, d / 2 * 0.55)]:
        pts += [[x, rr * math.cos(2 * math.pi * k / n + math.pi / n), rr * math.sin(2 * math.pi * k / n + math.pi / n)] for k in range(n)]
    h = A.hull(PB + "/Body", pts, A.mat("PTFE", (.97, .97, .96), .45))
    A.make_collider(h, A.pmat("ptfe", b["mu"], b["mu"] * 0.8, "min"), .0004)
    A.box(PB + "/Ring", (0, 0, 0), (0.0015, d * 1.005, d * 1.005), A.mat("PivotRing", (.3, .3, .32), .4), .0004)
    return {"path": PB}


def add_lab_props(A, spec):
    P = ROOT + "/LabProps"; info = {}
    glass = A.mat("BeakerGlass", (.85, .92, .95), .03, 0, opacity=0.3)
    A.prism(P + "/Beaker/Wall", (0.62, -0.30, BENCH_Z + 0.06), 0.043, 0.12, glass, 40)
    A.prism(P + "/Beaker/Lip", (0.62, -0.30, BENCH_Z + 0.121), 0.045, 0.002, glass, 40)
    info["beaker"] = P + "/Beaker"
    # magnetic stirrer hotplate (visual), wash bottle, small flasks
    A.box(P + "/Stirrer/Body", (0.66, 0.30, BENCH_Z + 0.04), (0.16, 0.20, 0.08), A.mat("StirrerWhite", (.93, .93, .93), .4), .01)
    A.box(P + "/Stirrer/Plate", (0.66, 0.31, BENCH_Z + 0.081), (0.13, 0.13, 0.004), A.mat("StirrerPlate", (.75, .75, .77), .3, .6), .002)
    A.prism(P + "/Stirrer/Knob", (0.66 + 0.081, 0.24, BENCH_Z + 0.03), 0.012, 0.012, A.mat("KnobBlack", (.05, .05, .05), .4), 20, axis="X")
    A.prism(P + "/WashBottle", (0.72, 0.05, BENCH_Z + 0.08), 0.032, 0.16, A.mat("LDPE", (.95, .95, .92), .5), 28)
    A.prism(P + "/WashBottle/Cap", (0.72, 0.05, BENCH_Z + 0.17), 0.012, 0.02, A.mat("CapRed", (.8, .1, .1), .4), 20)
    for k, (x, y) in enumerate([(0.62, 0.12), (0.60, -0.08)]):
        A.prism(P + f"/Flask{k}/Body", (x, y, BENCH_Z + 0.04), 0.045, 0.08, A.mat("FlaskGlass", (.85, .92, .95), .03, 0, opacity=0.3), 32, r_top=0.014)
        A.prism(P + f"/Flask{k}/Neck", (x, y, BENCH_Z + 0.10), 0.013, 0.04, A.mat("FlaskGlass", (.85, .92, .95), .03, 0, opacity=0.3), 24)
    return info


def add_lights(A, spec):
    rects = [("PanelA", (-0.3, 0.1, 2.95), (1.2, 0.6), 1800., 6000.), ("PanelB", (0.9, 0.1, 2.95), (1.2, 0.6), 1800., 6000.),
             ("KeyRoom", (2.0, -1.4, 2.0), (1.2, 0.9), 650., 5600.), ("Window", (-1.0, -0.8, 2.0), (1.0, 0.8), 350., 6800.)]
    return S.add_rect_lights(A, rects, (0.40, 0.0, 1.0), dome=(HDRI, 550., 0.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Cylinder" in p: return "cylinder"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def extra_state(env):
    return {}


def hud(env):
    try:
        sp = env.spec; b = env.part_state("bar")
        return f"Measured: stir bar height above the cylinder bottom {1000 * (b['pos'][2] - sp['cylinder']['bottom_z']):.0f} mm (rim at {1000 * sp['cylinder']['height']:.0f} mm)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; c = sp["cylinder"]; t = sp["tray"]; b = sp["bar"]
    st = env.part_state("bar")
    return {"objects": {"stir_bar": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                                     "size_m": {"length": round(b["length"], 4), "diameter": b["d"]},
                                     "note": "pos = centre; local x = bar axis; PTFE (low friction)"}},
            "fixtures": {"cylinder": {"axis_xy": [round(v, 5) for v in c["center_xy"]], "inner_diameter_m": round(c["inner_d"], 4),
                                      "rim_z": round(c["rim_z"], 5), "inner_bottom_z": round(c["bottom_z"], 5), "wall_m": c["wall"],
                                      "note": "glass, clamped in a retort stand (it does not move); do not press on it"},
                         "tray": {"center_xy": [round(v, 5) for v in t["center_xy"]], "inner_size_m": t["inner"], "floor_z": round(BENCH_Z + t["floor_t"], 5), "lip_height_m": t["lip"]},
                         "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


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
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a lab cell would have them; they do not follow the
    seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "cylinder": ((0.70, -0.22, 1.18), (0.44, 0.10, 1.00), 32.0),
        "into": ((0.47, 0.06, 1.42), (0.44, 0.10, 0.92), 45.0),        # from above, down the cylinder
        "tray": ((0.60, -0.54, 1.20), (0.30, -0.24, 0.90), 35.0),
    }

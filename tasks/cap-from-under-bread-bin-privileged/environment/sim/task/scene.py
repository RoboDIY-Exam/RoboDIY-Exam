"""Scene module of the RoboDIY Exam task cap-from-under-bread-bin.

Get the bottle cap out from under the bread bin onto the open counter.

A kitchen. On the counter in front of the robot stands a bread bin (400 mm wide, 300 mm deep, 160 mm tall), its roll
front toward the robot, on four feet that leave an 18 mm gap under it. A metal bottle cap (26 mm across, 6 mm tall)
has slid under it: it lies flat on the counter somewhere between 80 and 180 mm behind the bin's front face, up to 40 mm
to either side of its middle. Where it lies is hidden (not reported in either mode). The hand does not fit under the
bin, and a fingertip reaches at most about 45 mm into the gap.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the cap and the
tools can touch is a real PhysX collider (the counter top, the bin's body and its four feet); the room around is
visual only. The bin is static (it does not move).

Declared mechanisms: none. The cap is a free rigid body.
"""
import math

import numpy as np
from pxr import UsdGeom, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "cap-from-under-bread-bin"
TITLE = "Get the cap out from under the bread bin"
GOAL = "Get the bottle cap out from under the bread bin onto the open counter in front of it."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 36000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the cap = a free rigid body; where it lies under the bread bin is hidden"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: where the cap lies under the bread bin."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.25, -1.20, 1.40), (0.56, 0.02, 0.86), 24.0)
PIP_OFF = (-0.22, -0.26, 0.10)
PIP_FOCAL = 30.0
PARTS = {"cap": ROOT + "/Cap"}
SEALABLE = {"cap": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]                # none: the cap is a free body
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
BIN = (0.300, 0.400, 0.160)                   # bread bin body: depth (x), width (y), height (z); its front faces -x
GAP = 0.018                                   # the gap under the body (the feet's height)
FOOT = 0.020                                  # the feet: 20 x 20 mm, inset 20 mm from the body's edges
FOOT_IN = 0.020
CAP_R, CAP_H, CAP_MASS = 0.013, 0.006, 0.006
DEPTH_RANGE = (0.080, 0.180)                  # the cap's centre behind the front face (hidden)
SIDE_RANGE = 0.040                            # the cap's centre to either side of the bin's middle (hidden)
OUT_MIN = 0.015                               # success: the cap's centre at least this far in front of the front face


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    fx, fy, yaw = 0.55 + j(0.015), 0.0 + j(0.030), j(5.0)        # the middle of the front face (at counter level)
    depth = float(rng.uniform(*DEPTH_RANGE)); side = j(SIDE_RANGE); cap_yaw = j(180.0)   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    cx, cy = _rot(yaw, BIN[0] / 2, 0.0)
    px, py = _rot(yaw, depth, side)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + GAP + BIN[2] + 0.06,
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "bin": {"front_xy": r5([fx, fy]), "center_xy": r5([fx + cx, fy + cy]), "yaw_deg": round(yaw, 3),
                "size": list(BIN), "gap": GAP, "bottom_z": round(BT + GAP, 5), "top_z": round(BT + GAP + BIN[2], 5)},
        "cap": {"xy": r5([fx + px, fy + py]), "yaw_deg": round(cap_yaw, 2), "r": CAP_R, "h": CAP_H, "mass": CAP_MASS,
                "depth_m": round(depth, 5), "side_m": round(side, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.xy, cap.depth_m, cap.side_m (where the cap lies under the bread bin)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, walls, a splashback behind the counter, wall cabinets, a window, a fridge, a
    kettle and a fruit bowl. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.15, BT + 0.30), (0.01, 1.4, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.30, 0.25, 0.80)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.80, 1.25, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (0.55, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.55, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.55 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The counter: a 40 mm laminate top (collider) on sage cabinets, the robot's riser plate."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .45, .4))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"counter_top_z": BT}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["counter"] = add_counter(A, spec)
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


def add_task(A, spec):
    m = spec["bin"]; fx, fy = m["front_xy"]; yaw = m["yaw_deg"]
    D, W, H = BIN
    PB = ROOT + "/BreadBin"
    A.xform(PB, (fx, fy, BT), yaw)                                 # local frame: the front face's middle at counter level
    cream = A.mat("BinEnamel", (.88, .84, .74), .35, .1)
    wood = A.mat("BinLidOak", (.62, .44, .26), .5)
    dark = A.mat("BinDark", (.07, .06, .05), .5)
    steel = A.mat("BinKnob", (.72, .73, .75), .25, .9)
    pmb = A.pmat("bin_enamel", .35, .3)
    A.box(PB + "/Body", (D / 2, 0, GAP + H / 2), (D, W, H), cream, .006)
    A.collider_box(PB + "/BodyCol", (D / 2, 0, GAP + H / 2), (D, W, H), pmb, .0005)
    A.box(PB + "/LidTop", (D / 2, 0, GAP + H + 0.004), (D - 0.01, W - 0.01, 0.008), wood, .003)
    A.box(PB + "/RollFront", (-0.002, 0, GAP + H * 0.56), (0.004, W - 0.03, H * 0.70), wood, .003)
    for k in range(9):
        A.box(PB + f"/Slat{k}", (-0.0045, 0, GAP + H * 0.23 + k * H * 0.0815), (0.001, W - 0.03, 0.002), dark, .0005)
    A.box(PB + "/Knob", (-0.012, 0, GAP + H * 0.30), (0.016, 0.06, 0.014), steel, .004)
    A.box(PB + "/Label", (-0.0045, 0, GAP + H * 0.12), (0.001, 0.12, 0.022), A.mat("BinLabel", (.25, .32, .40), .5), .001)
    A.box(PB + "/Underside", (D / 2, 0, GAP + 0.0005), (D - 0.004, W - 0.004, 0.001), dark, .0003)
    pmf = A.pmat("rubber_feet", .8, .7)
    for sx in (FOOT / 2 + FOOT_IN, D - FOOT / 2 - FOOT_IN):
        for sy in (-W / 2 + FOOT / 2 + FOOT_IN, W / 2 - FOOT / 2 - FOOT_IN):
            nm = f"/Foot{'B' if sx > D / 2 else 'F'}{'L' if sy > 0 else 'R'}"
            A.box(PB + nm, (sx, sy, GAP / 2), (FOOT, FOOT, GAP), dark, .002)
            A.collider_box(PB + nm + "Col", (sx, sy, GAP / 2), (FOOT, FOOT, GAP), pmf, .0005)
    # ---- the cap: a crown cap lying open side down, a free rigid body
    c = spec["cap"]; cx, cy = c["xy"]
    cp = S._rigid(A, PARTS["cap"], (cx, cy, BT), c["yaw_deg"], CAP_MASS)
    PhysxSchema.PhysxRigidBodyAPI(cp).CreateEnableSpeculativeCCDAttr(True)
    _prism_hull(A, PARTS["cap"] + "/Col", _poly(CAP_R, 21), 0.0, CAP_H, None, A.pmat("cap_steel", .4, .35), .0004, invisible=True)
    gold = A.mat("CapGold", (.80, .62, .20), .3, .9)
    A.prism(PARTS["cap"] + "/Vis/Body", (0, 0, CAP_H / 2), CAP_R, CAP_H, gold, 21)
    A.prism(PARTS["cap"] + "/Vis/Top", (0, 0, CAP_H + 0.0002), CAP_R - 0.003, 0.0004, A.mat("CapPrint", (.70, .12, .10), .5), 32)
    return {"bin": PB, "cap": PARTS["cap"]}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (-0.6, -1.2, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.55, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/BreadBin" in p: return "bread bin"
    if "/Bench/" in p: return "counter"
    return None


def _ux(spec):
    a = math.radians(spec["bin"]["yaw_deg"])
    return np.array([math.cos(a), math.sin(a), 0.0])


def out_mm(spec, pos):
    """How far the cap's centre is in front of the bread bin's front face (mm; negative = behind it, under the bin)."""
    m = spec["bin"]
    return 1000.0 * float((np.array(m["front_xy"]) - np.asarray(pos, float)[:2]) @ _ux(spec)[:2])


def extra_state(env):
    """30 Hz: cap_out_mm (the cap's centre in front of the front face, mm); the first time it is out OUT_MIN, the event
    cap_out."""
    st = getattr(env, "_cp", None)
    if st is None:
        st = env._cp = {"out": False}
    o = out_mm(env.spec, env.part_state("cap")["pos"])
    if not st["out"] and o >= OUT_MIN * 1000:
        st["out"] = True
        env.event("cap_out", out_mm=round(o, 2), label="the cap is out from under the bread bin")
    return {"cap_out_mm": round(o, 2)}


def hud(env):
    try:
        o = out_mm(env.spec, env.part_state("cap")["pos"])
        return f"Measured: cap {o:.0f} mm in front of the bread bin" if o > 0 else f"Measured: cap {-o:.0f} mm under the bread bin"
    except Exception:
        return ""


def privileged_observation(env):
    """The fixtures exactly; NOT the cap (where it lies is hidden in both modes)."""
    sp = env.spec; m = sp["bin"]
    fx = {"bread_bin": {"front_xy": m["front_xy"], "center_xy": m["center_xy"], "yaw_deg": m["yaw_deg"], "size_m": list(BIN),
                        "gap_m": GAP, "bottom_z": m["bottom_z"], "top_z": m["top_z"],
                        "feet": {"size_m": [FOOT, FOOT, GAP], "inset_m": FOOT_IN},
                        "note": "static; its front faces minus its local x; front_xy = the middle of the front face at counter "
                                "level; the body's underside is 18 mm above the counter, on four feet at its corners"},
          "cap": {"r_m": CAP_R, "h_m": CAP_H, "mass_kg": CAP_MASS,
                  "note": "a crown cap lying flat on the counter under the bread bin, 80-180 mm behind the front face and "
                          "up to 40 mm to either side of the bin's middle; where exactly is not reported"},
          "worktop_z": BT, "counter_x": [COUNTER_X0, COUNTER_X1], "counter_y": [COUNTER_Y0, COUNTER_Y1],
          "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": {}, "fixtures": fx}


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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. None of them sees under the
    bread bin. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "bin_front": ((0.18, -0.30, BT + 0.40), (0.55, 0.0, BT + 0.05), 26.0),   # the counter in front of the bin
        "bin_side": ((0.48, -0.55, BT + 0.30), (0.58, 0.0, BT + 0.03), 30.0),    # the front edge from the side
    }

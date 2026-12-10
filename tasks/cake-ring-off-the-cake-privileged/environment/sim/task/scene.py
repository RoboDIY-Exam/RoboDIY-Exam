"""Scene module of the RoboDIY Exam task cake-ring-off-the-cake.

Lift the stainless cake ring off the mousse cake without touching the cake, and set it down on the counter beside it.

A kitchen. On the counter in front of the robot stands a mousse cake on a gold cake board, still in the stainless ring
it was set in: the ring is 159 mm across and 60 mm tall, 1.5 mm thick, and the cake fills it to the rim, 3 mm clear of
its wall all round. The ring sticks to the set cream: it comes off only once the lift exceeds a hidden force (6-14 N).
The stock fingers open to 80 mm, far less than the ring, and there is no room inside it.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the ring and the
tools can touch is a real PhysX collider (the counter top, the cake board and the cake: static); the room around is
visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the sticking: a breakable D6 joint world -> ring (/World/Cell/Mech/RingStick) that holds the ring's height and
    keeps it level (transZ, rotX, rotY locked; the other axes free), with the ring hanging 0.5 mm above the board;
    PhysX breaks it when its constraint force exceeds the hidden break-away force.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "cake-ring-off-the-cake"
TITLE = "Lift the ring off the mousse cake"
GOAL = "Lift the cake ring off the mousse cake without touching the cake, and set it down on the counter beside it."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 37000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the ring's sticking = declared breakable joint (break-away force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the ring sticks to the cake."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.32), (0.46, -0.02, 0.86), 28.0)
PIP_OFF = (0.16, -0.20, 0.12)
PIP_FOCAL = 34.0
PARTS = {"ring": ROOT + "/Ring"}
SEALABLE = {"ring": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J = ROOT + "/Mech/RingStick"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
BOARD_R, BOARD_T = 0.140, 0.004               # the gold cake board
CAKE_R, CAKE_H = 0.075, 0.0645                # the cake (on the board; its top level with the ring's rim)
RING_RIN, RING_ROUT, RING_H = 0.078, 0.0795, 0.060
HANG = 0.0005                                 # the ring hangs this far above the board while it sticks
RING_MASS = 0.25
CLEAR_R = 0.20                                # success: the ring's centre at least this far from the cake's


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy = 0.48 + j(0.015), 0.05 + j(0.030)
    ring_yaw = j(180.0)
    stick = float(rng.uniform(6.0, 14.0))     # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + BOARD_T + CAKE_H + 0.06,
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "board": {"center_xy": r5([cx, cy]), "r": BOARD_R, "top_z": round(BT + BOARD_T, 5)},
        "cake": {"center_xy": r5([cx, cy]), "r": CAKE_R, "top_z": round(BT + BOARD_T + CAKE_H, 5)},
        "ring": {"center_xy": r5([cx, cy]), "r_in": RING_RIN, "r_out": RING_ROUT, "h": RING_H, "mass": RING_MASS,
                 "bottom_z": round(BT + BOARD_T + HANG, 5), "rim_z": round(BT + BOARD_T + HANG + RING_H, 5),
                 "yaw_deg": round(ring_yaw, 2), "break_away_N": round(stick, 4)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["ring.break_away_N (how hard the ring sticks to the cake)"],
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


def _ring_local(A, path, r_in, r_out, z0, z1, pm, n=24, offset=.0003):
    """Ring of n convex sectors in the parent body's frame (inner faces tangent to r_in), invisible colliders."""
    half = math.pi / n; out = []
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            for rr in (r_in / math.cos(half), r_out / math.cos(half)):
                for z in (z0, z1):
                    pts.append([rr * c, rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible(); out.append(h)
    return out


def add_task(A, spec):
    b = spec["board"]; cx, cy = b["center_xy"]
    gold = A.mat("CakeBoardGold", (.85, .70, .30), .3, .8)
    PB = ROOT + "/CakeBoard"
    _prism_hull(A, PB + "/Disc", [(cx + x, cy + y) for x, y in _poly(BOARD_R, 48)], BT, BT + BOARD_T, gold, A.pmat("board", .5, .45), .0004)
    PC = ROOT + "/Cake"
    z0 = BT + BOARD_T
    _prism_hull(A, PC + "/Col", [(cx + x, cy + y) for x, y in _poly(CAKE_R, 48)], z0, z0 + CAKE_H, None, A.pmat("mousse", .6, .5), .0004, invisible=True)
    layers = [(0.000, 0.012, (.38, .22, .14)), (0.012, 0.030, (.88, .80, .70)), (0.030, 0.034, (.45, .28, .18)),
              (0.034, 0.060, (.93, .72, .74)), (0.060, CAKE_H, (.70, .10, .18))]   # sponge, cream, sponge, berry mousse, glaze
    for k, (a0, a1, col) in enumerate(layers):
        A.prism(PC + f"/Layer{k}", (cx, cy, z0 + (a0 + a1) / 2), CAKE_R, a1 - a0, A.mat(f"CakeLayer{k}", col, .55), 48)
    for k in range(8):                                                 # berries on top (visual)
        a = 2 * math.pi * k / 8 + 0.2
        A.prism(PC + f"/Berry{k}", (cx + 0.050 * math.cos(a), cy + 0.050 * math.sin(a), z0 + CAKE_H + 0.004), 0.007, 0.008,
                A.mat("Raspberry", (.70, .08, .15), .6), 12)
    A.prism(PC + "/Mint", (cx, cy, z0 + CAKE_H + 0.003), 0.012, 0.004, A.mat("Mint", (.20, .55, .25), .6), 8)
    # ---- the ring: a free rigid body hanging 0.5 mm above the board, held by the declared sticking (post_build)
    r = spec["ring"]
    rp = S._rigid(A, PARTS["ring"], (cx, cy, r["bottom_z"]), r["yaw_deg"], RING_MASS)
    PhysxSchema.PhysxRigidBodyAPI(rp).CreateEnableSpeculativeCCDAttr(True)
    UsdPhysics.MassAPI(rp).CreateDiagonalInertiaAttr(Gf.Vec3f(9e-4, 9e-4, 1.6e-3))
    _ring_local(A, PARTS["ring"] + "/Col", RING_RIN, RING_ROUT, 0.0, RING_H, A.pmat("ring_steel", .4, .35), n=40)
    steel = A.mat("RingSteel", (.82, .83, .85), .18, 1.0)
    n = 64; half = math.pi / n                                         # visual: a smooth thin wall (hull segments)
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s_ = math.cos(a + da), math.sin(a + da)
            for rr in (RING_RIN / math.cos(half), RING_ROUT / math.cos(half)):
                for z in (0.0, RING_H):
                    pts.append([rr * c, rr * s_, z])
        A.hull(PARTS["ring"] + f"/Vis/W{k:02d}", pts, steel)
    return {"board": PB, "cake": PC, "ring": PARTS["ring"]}


def post_build(H, spec):
    """Declared mechanism: the sticking = a breakable D6 joint world -> ring that locks the ring's height and keeps it
    level (transZ, rotX, rotY 0..0; the other axes free); PhysX breaks it when its constraint force exceeds the hidden
    break-away force."""
    stage = H["stage"]; r = spec["ring"]; cx, cy = r["center_xy"]
    k = UsdPhysics.Joint.Define(stage, STICK_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["ring"])])
    kp = k.GetPrim()
    for ax in ("transZ", "rotX", "rotY"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    h = math.radians(r["yaw_deg"]) / 2
    q = Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))
    k.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(r["bottom_z"]))); k.CreateLocalRot0Attr(q)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(float(r["break_away_N"])); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"ring_stick": STICK_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Cake/" in p: return "cake"
    if "/CakeBoard" in p: return "cake board"
    if "/Bench/" in p: return "counter"
    return None


def _tilt_deg(q):
    w, x, y, z = q
    zz = 1 - 2 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def ring_geom(spec, st):
    """The ring's lift (mm above where it hung), its centre's distance from the cake's (m) and its tilt (deg)."""
    p = np.asarray(st["pos"], float); c = np.array(spec["cake"]["center_xy"])
    return 1000.0 * (p[2] - spec["ring"]["bottom_z"]), float(np.linalg.norm(p[:2] - c)), _tilt_deg(st["quat_wxyz"])


def extra_state(env):
    """30 Hz: ring_lift_mm, ring_off_m (its centre's distance from the cake's), ring_tilt_deg; the first time it has
    risen 1 mm, the event ring_freed (the declared sticking has let go)."""
    st = getattr(env, "_rg", None)
    if st is None:
        st = env._rg = {"freed": False}
    lift, off, tilt = ring_geom(env.spec, env.part_state("ring"))
    if not st["freed"] and lift > 1.0:
        st["freed"] = True
        env.event("ring_freed", lift_mm=round(lift, 2), label="declared: the ring stopped sticking")
    return {"ring_lift_mm": round(lift, 2), "ring_off_m": round(off, 5), "ring_tilt_deg": round(tilt, 3), "ring_freed": bool(st["freed"])}


def hud(env):
    try:
        lift, off, tilt = ring_geom(env.spec, env.part_state("ring"))
        return f"Measured: ring {lift:.0f} mm up, {1000 * off:.0f} mm from the cake's centre, tilted {tilt:.1f} deg"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec
    s = env.part_state("ring")
    lift, off, tilt = ring_geom(sp, s)
    objs = {"ring": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(),
                     "r_in_m": RING_RIN, "r_out_m": RING_ROUT, "h_m": RING_H, "mass_kg": RING_MASS, "lift_m": round(lift / 1000, 5),
                     "note": "pos = the middle of the ring's bottom edge; how hard it sticks to the cake is not reported"}}
    fx = {"cake": {"center_xy": sp["cake"]["center_xy"], "r_m": CAKE_R, "top_z": sp["cake"]["top_z"],
                   "note": "static; it fills the ring to its rim, 3 mm clear of the ring's wall; it must not be touched"},
          "cake_board": {"center_xy": sp["board"]["center_xy"], "r_m": BOARD_R, "top_z": sp["board"]["top_z"]},
          "worktop_z": BT, "counter_x": [COUNTER_X0, COUNTER_X1], "counter_y": [COUNTER_Y0, COUNTER_Y1],
          "robot_base_xyz": sp["robot_base"],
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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "cake_side": ((0.48, -0.40, BT + 0.12), (0.48, 0.05, BT + 0.04), 30.0),    # the ring and the cake from the side
        "cake_top": ((0.30, 0.05, BT + 0.55), (0.48, 0.05, BT + 0.06), 28.0),      # from above
    }

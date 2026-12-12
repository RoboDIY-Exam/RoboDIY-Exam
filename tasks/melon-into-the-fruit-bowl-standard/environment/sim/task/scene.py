"""Scene module of the RoboDIY Exam task melon-into-the-fruit-bowl.

Put the melon from its cork ring into the fruit bowl.

A kitchen (the kitchen of the carafe task). On the counter, to the robot's right, a round honeydew melon, 140 mm across,
sits on a cork ring (so it does not roll); how heavy it is is hidden (1.2-2.0 kg). Beyond it, to the left, a wide
ceramic fruit bowl. The melon is far wider than the stock fingers open (80 mm), and round, with nothing to hook.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the melon and the
tools can touch is a real PhysX collider (the counter top; the cork ring and the bowl: its floor and a ring of wall
sectors, static; the melon: one convex piece, a rigid body); the kitchen around is visual only.
No declared mechanism.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "melon-into-the-fruit-bowl"
TITLE = "Melon into the fruit bowl"
GOAL = "Put the melon from its cork ring into the fruit bowl."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 111000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the melon's mass is not reported"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how heavy the melon is."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -0.90, 1.45), (0.46, -0.02, 0.90), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 35.0
PARTS = {"melon": ROOT + "/Melon"}
SEALABLE = {"melon": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
MELON_R, MELON_MU = 0.070, 0.6
MASS = (1.2, 2.0)                             # hidden
RING = (0.038, 0.056, 0.014)                  # the cork ring: inner, outer radius, tall
BOWL_FLAT, BOWL_R, BOWL_H, BOWL_T = 0.080, 0.150, 0.075, 0.007   # the bowl: its flat floor's radius, its rim's (inner) radius, tall, wall
BOWL_FLOOR = 0.010                            # its floor above the counter
ON_TOL = {"r_mm": 60.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    mx, my = 0.44 + j(0.015), -0.20 + j(0.015)                 # the melon on its ring
    bx, by = 0.52 + j(0.015), 0.16 + j(0.015)                   # the bowl
    mass = float(rng.uniform(*MASS))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    zc = BT + RING[2] + _rest_up()                                     # resting on the ring's inner edge
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + 0.30, 5),
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "melon": {"pos": r5([mx, my, zc]), "mass_kg": round(mass, 4)},
        "ring": {"center_xy": r5([mx, my]), "top_z": round(BT + RING[2], 5)},
        "bowl": {"center_xy": r5([bx, by]), "floor_z": round(BT + BOWL_FLOOR, 5), "rim_z": round(BT + BOWL_FLOOR + BOWL_H, 5), "rim_r": BOWL_R},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["melon.mass_kg (how heavy the melon is)"],
    }
    return spec


def _rest_up():
    """The melon's middle above the ring's top when it sits on the ring's inner edge."""
    return math.sqrt(MELON_R ** 2 - RING[0] ** 2)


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
    A.prism(P + "/Kettle", (0.82, 0.62, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.60, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.60 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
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
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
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


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)



def _sphere_pts(r, n_lat=9, n_lon=18):
    pts = [[0.0, 0.0, r], [0.0, 0.0, -r]]
    for i in range(1, n_lat):
        th = math.pi * i / n_lat
        for k in range(n_lon):
            ph = 2 * math.pi * k / n_lon + (0.5 * math.pi / n_lon if i % 2 else 0.0)
            pts.append([r * math.sin(th) * math.cos(ph), r * math.sin(th) * math.sin(ph), r * math.cos(th)])
    return pts


def add_task(A, spec):
    """The cork ring and the bowl (static), the melon (a rigid body)."""
    rg = spec["ring"]; rx, ry = rg["center_xy"]; PR = ROOT + "/CorkRing"
    A.xform(PR, (rx, ry, BT), 0.0)
    cork = A.mat("Cork", (.62, .45, .28), .85)
    _shell(A, PR + "/Col", [(RING[0], RING[1], 0.0), (RING[0], RING[1], RING[2])], 24, pm=A.pmat("cork", .7, .6))
    _shell(A, PR + "/Look", [(RING[0], RING[1], 0.0), (RING[0], RING[1], RING[2])], 48, look=cork)
    b = spec["bowl"]; bx, by = b["center_xy"]; PB = ROOT + "/Bowl"
    A.xform(PB, (bx, by, BT), 0.0)
    glaze = A.mat("BowlGlaze", (.16, .36, .52), .22); inside = A.mat("BowlInside", (.92, .90, .84), .25)
    pm = A.pmat("bowl_glaze", .45, .4)
    wall = []
    for k in range(5):
        u = k / 4.0; ri = BOWL_FLAT + (BOWL_R - BOWL_FLAT) * u; z = BOWL_FLOOR + BOWL_H * u
        wall.append((ri, ri + BOWL_T * 1.4, z))
    _hull(A, PB + "/FloorCol", _prism(_poly(BOWL_FLAT + 0.004, 32), 0.0, BOWL_FLOOR), pm=pm)
    _shell(A, PB + "/WallCol", [(BOWL_FLAT - 0.001, BOWL_FLAT + 0.004, 0.0)] + wall, 32, pm=pm)
    _hull(A, PB + "/Floor", _prism(_poly(BOWL_FLAT + 0.004, 64), 0.0, BOWL_FLOOR), inside)
    _shell(A, PB + "/Wall", [(BOWL_FLAT - 0.001, BOWL_FLAT + 0.004, 0.0)] + wall, 64, look=glaze)
    A.prism(PB + "/Foot", (0.0, 0.0, 0.004), BOWL_FLAT * 0.8, 0.008, glaze, 48)
    m = spec["melon"]; PM = PARTS["melon"]
    mp = S._rigid(A, PM, tuple(float(v) for v in m["pos"]), 0.0, float(m["mass_kg"]))
    I = 0.4 * float(m["mass_kg"]) * MELON_R ** 2
    UsdPhysics.MassAPI(mp).CreateDiagonalInertiaAttr(Gf.Vec3f(I, I, I))
    UsdPhysics.MassAPI(mp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.0))
    _hull(A, PM + "/Col", _sphere_pts(MELON_R), pm=A.pmat("melon_rind", MELON_MU, MELON_MU - 0.05), offset=0.0004)
    rind = A.mat("MelonRind", (.78, .80, .52), .55); net = A.mat("MelonNet", (.66, .68, .42), .65)
    _hull(A, PM + "/Rind", _sphere_pts(MELON_R - 0.0003, 14, 28), rind)
    for k in range(6):                                     # faint ribs (visual)
        a = math.pi * k / 6
        pts = [[(MELON_R + 0.0002) * math.sin(t) * math.cos(a + d), (MELON_R + 0.0002) * math.sin(t) * math.sin(a + d), (MELON_R + 0.0002) * math.cos(t)]
               for t in np.linspace(0.15, math.pi - 0.15, 10) for d in (-0.012, 0.012)]
        _hull(A, PM + f"/Rib{k}", pts, net)
    A.prism(PM + "/Stem", (0.0, 0.0, MELON_R + 0.003), 0.004, 0.008, A.mat("MelonStem", (.45, .38, .20), .7), 10)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PM)).CreateAngularDampingAttr(1.0)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PM)).CreateLinearDampingAttr(0.1)
    return {"ring": PR, "bowl": PB, "melon": PM}


def post_build(H, spec):
    return {}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/CorkRing" in p: return "cork ring"
    if "/Bowl" in p: return "bowl"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def melon_geom(spec, st):
    """The melon: its middle, its middle's distance from the bowl's centre (m), its lowest point above the bowl's floor
    (m), whether it rests in the bowl (its middle within 60 mm of the bowl's centre and below the bowl's rim)."""
    c = np.asarray(st["pos"], float); b = spec["bowl"]
    r = float(math.hypot(c[0] - b["center_xy"][0], c[1] - b["center_xy"][1]))
    low = float(c[2] - MELON_R)
    return {"c": c, "bowl_r": r, "above_floor": float(low - b["floor_z"]), "low": low,
            "in_bowl": bool(r * 1000 <= ON_TOL["r_mm"] and c[2] < b["rim_z"]),
            "lifted": float(c[2] - spec["melon"]["pos"][2])}


def extra_state(env):
    """30 Hz: melon_lifted (latched: it rose 10 mm off its ring), melon_in_bowl, melon_bowl_r_mm (its middle from the
    bowl's centre), melon_above_floor_mm (its lowest point above the bowl's floor), melon_low_z. Events: melon_lifted,
    melon_in_bowl."""
    st = getattr(env, "_ml", None)
    if st is None:
        st = env._ml = {"lifted": False, "in": False}
    g = melon_geom(env.spec, env.part_state("melon"))
    if not st["lifted"] and g["lifted"] > 0.010:
        st["lifted"] = True
        env.event("melon_lifted", label="the melon is off its ring")
    if not st["in"] and g["in_bowl"]:
        st["in"] = True
        env.event("melon_in_bowl", label="the melon is in the bowl")
    return {"melon_lifted": bool(st["lifted"]), "melon_in_bowl": g["in_bowl"], "melon_bowl_r_mm": round(1000 * g["bowl_r"], 2),
            "melon_above_floor_mm": round(1000 * g["above_floor"], 2), "melon_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "no declared mechanism: the melon is a free rigid body (its mass hidden); the ring and the bowl are static. "
                    "No pose writes to parts."}


def hud(env):
    try:
        g = melon_geom(env.spec, env.part_state("melon"))
        return f"Measured: melon {1000 * g['bowl_r']:.0f} mm from the bowl's centre · {1000 * g['above_floor']:+.0f} mm above its floor"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("melon"); g = melon_geom(sp, st)
    objs = {"melon": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "radius_m": MELON_R,
                      "friction": MELON_MU, "in_bowl": g["in_bowl"], "lowest_above_bowl_floor_m": round(g["above_floor"], 5),
                      "note": "pos = its middle; a sphere 140 mm across; its mass is not reported"}}
    rg = sp["ring"]; b = sp["bowl"]
    fx = {"cork_ring": {"center_xy": rg["center_xy"], "top_z": rg["top_z"], "inner_r_m": RING[0], "outer_r_m": RING[1]},
          "bowl": {"center_xy": b["center_xy"], "floor_z": b["floor_z"], "flat_floor_r_m": BOWL_FLAT, "rim_z": b["rim_z"], "rim_r_m": BOWL_R},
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


    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "melon": ((0.70, -0.50, BT + 0.30), (0.44, -0.20, BT + 0.08), 28.0),
        "bowl": ((0.75, -0.10, BT + 0.45), (0.52, 0.16, BT + 0.04), 28.0),
    }

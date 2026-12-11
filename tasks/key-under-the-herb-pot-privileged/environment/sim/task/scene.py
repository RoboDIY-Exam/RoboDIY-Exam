"""Scene module of the RoboDIY Exam task key-under-the-herb-pot.

The spare key is under one of the three herb pots in the window box: put it in the key bowl and leave the pots as they
were.

A kitchen counter by the window. A shallow window box (a gravel tray: inside 150 x 530 mm, its walls 25 mm above its
floor) stands on the counter, its length along y; in it stand three terracotta herb pots in a row, 190 mm apart (each
1.2-1.6 kg with its soil: a rim 132 mm across and 20 mm tall on a tapered body, 126 mm tall in all, on a 13 mm foot
ring).
Under one of them, inside its foot ring, lies the spare key on a wooden tag (hidden: which pot). The rims are wider than the stock
fingers open; slid along the box, a pot drags the key with its foot ring, and it cannot be tipped far enough to show the
key. A key bowl stands on the counter to the left.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool, a pot or
the key can touch is a real PhysX collider (the counter, the window box, the bowl: static; the three pots and the key:
rigid bodies); the kitchen around is visual only. No declared mechanisms. The key's pose is not reported (privileged
twin) until the pot over it has been lifted 30 mm or moved 70 mm.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "key-under-the-herb-pot"
TITLE = "Key under the herb pot"
GOAL = ("The spare key is under one of the three herb pots in the window box: put it in the key bowl and leave the pots "
        "as they were.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 87000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · which pot hides the key is hidden"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: which herb pot the key is under."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.85, 1.45), (0.44, 0.02, 0.92), 30.0)
PIP_OFF = (0.10, -0.18, 0.10)
PIP_FOCAL = 35.0
PARTS = {"pot0": ROOT + "/Pot0", "pot1": ROOT + "/Pot1", "pot2": ROOT + "/Pot2", "key": ROOT + "/Key"}
SEALABLE = {"pot0": False, "pot1": False, "pot2": False, "key": False}
DECLARED_JOINTS = []
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
BOX_IN = (0.150, 0.530)                       # the window box inside: x, y
BOX_WALL, BOX_FLOOR, BOX_H = 0.008, 0.008, 0.025   # its walls' thickness, its floor, its walls above its floor
SPACING = 0.190                               # the pots
FOOT = (0.044, 0.050, 0.013)                  # a pot's foot ring: inner, outer radius, height
BODY = (0.050, 0.060, 0.093)                  # its tapered body: bottom, top radius, height (on the foot)
RIM = (0.066, 0.020)                          # its rim band: radius, height (on the body)
POT_MASS = (1.2, 1.6)
POT_MU = 0.6
KEY = (0.071, 0.0025, 0.010)                  # the key on its tag: length in all, the blade's thickness, the tag's (a wooden tag 40 x 24 mm; a blade 31 x 8 mm)
KEY_MASS, KEY_MU = 0.018, 0.5
BOWL = (0.050, 0.020)                         # the key bowl: inner radius, rim above its floor
REVEAL_UP, REVEAL_MOVE = 0.030, 0.070


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.47 + j(0.012), 0.0 + j(0.012)
    pots = []
    for k in range(3):
        pots.append({"xy": [round(bx + j(0.003), 5), round(by + (k - 1) * SPACING + j(0.003), 5)], "mass": round(float(rng.uniform(*POT_MASS)), 4)})
    hide = int(rng.integers(3))                                        # hidden
    kyaw = float(rng.uniform(-180.0, 180.0)); kdx, kdy = j(0.003), j(0.003)
    gx, gy = 0.30 + j(0.010), 0.37 + j(0.010)
    zf = BT + BOX_FLOOR
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": zf + FOOT[2] + BODY[2] + RIM[1] + 0.10,
        "box": {"center_xy": r5([bx, by]), "inner": list(BOX_IN), "floor_z": round(zf, 5), "wall_top_z": round(zf + BOX_H, 5), "wall": BOX_WALL},
        "pots": pots, "pot_rim_z": [round(zf + FOOT[2] + BODY[2], 5), round(zf + FOOT[2] + BODY[2] + RIM[1], 5)],
        "key": {"under": hide, "xy": r5([pots[hide]["xy"][0] + kdx, pots[hide]["xy"][1] + kdy]), "yaw_deg": round(kyaw, 2)},
        "bowl": {"center_xy": r5([gx, gy]), "r": BOWL[0], "floor_z": round(BT + 0.004, 5), "rim_z": round(BT + 0.004 + BOWL[1], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["key.under (which pot the key is under)", "key pose until revealed", "pots[*].mass"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------- the kitchen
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
    A.prism(P + "/Kettle", (0.62, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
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
def _ring_pts(r, n, z, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n)]


def add_task(A, spec):
    """The window box (static: its floor and four walls; the gravel visual), the three herb pots (rigid bodies, origin =
    the middle of the foot ring's underside: the foot ring as 16 convex segments, the tapered body and the rim band as
    convex hulls; the soil and the herbs visual), the key (a rigid body, origin = the middle of its underside: the bow
    and the blade), the key bowl (static)."""
    b = spec["box"]; bx, by = b["center_xy"]; zf = b["floor_z"]; X, Y = BOX_IN; W = BOX_WALL
    trough = A.mat("WindowBoxGrey", (.40, .42, .40), .7); pb = A.pmat("window_box", .6, .55)
    P = ROOT + "/Box"
    parts = [("Floor", (bx, by, BT + BOX_FLOOR / 2), (X + 2 * W, Y + 2 * W, BOX_FLOOR)),
             ("WallXM", (bx - X / 2 - W / 2, by, zf + BOX_H / 2), (W, Y + 2 * W, BOX_H)), ("WallXP", (bx + X / 2 + W / 2, by, zf + BOX_H / 2), (W, Y + 2 * W, BOX_H)),
             ("WallYM", (bx, by - Y / 2 - W / 2, zf + BOX_H / 2), (X, W, BOX_H)), ("WallYP", (bx, by + Y / 2 + W / 2, zf + BOX_H / 2), (X, W, BOX_H))]
    for n_, c_, s_ in parts:
        A.box(P + "/" + n_, c_, s_, trough, .002)
        A.collider_box(P + "/" + n_ + "Col", c_, s_, pb, .0004)
    pebble = A.mat("Gravel", (.62, .60, .56), .9)
    rng = np.random.default_rng(5)
    for k in range(60):                                                # gravel (visual), clear of the pots' feet
        px, py = bx + rng.uniform(-X / 2 + 0.006, X / 2 - 0.006), by + rng.uniform(-Y / 2 + 0.006, Y / 2 - 0.006)
        if min(math.hypot(px - p["xy"][0], py - p["xy"][1]) for p in spec["pots"]) < 0.062:
            continue
        A.prism(P + f"/Pebble{k}", (px, py, zf + 0.002), 0.004, 0.004, pebble, 8)
    terra = A.mat("Terracotta", (.72, .38, .22), .8); soil = A.mat("PotSoil", (.20, .14, .09), .95)
    leaf = A.mat("BasilLeaf", (.20, .48, .16), .6); stem = A.mat("HerbStem", (.30, .45, .18), .6)
    pp = A.pmat("terracotta", POT_MU, POT_MU - 0.05)
    fz0, fz1 = 0.0, FOOT[2]; bz1 = FOOT[2] + BODY[2]; rz1 = bz1 + RIM[1]
    for k, pt in enumerate(spec["pots"]):
        Pn = PARTS["pot%d" % k]; x, y = pt["xy"]
        S._rigid(A, Pn, (x, y, zf), 0.0, float(pt["mass"]))
        n = 16; half = math.pi / n
        for s_ in range(n):                                            # the foot ring
            a = 2 * math.pi * s_ / n; pts = []
            for da in (-half, half):
                for rr in (FOOT[0] / math.cos(half), FOOT[1] / math.cos(half)):
                    for z in (fz0, fz1):
                        pts.append([rr * math.cos(a + da), rr * math.sin(a + da), z])
            h = A.hull(f"{Pn}/Foot{s_:02d}", pts, terra); A.make_collider(h, pp, .0003)
        body = _ring_pts(BODY[0], 32, fz1) + _ring_pts(BODY[1], 32, bz1)
        h = A.hull(Pn + "/Body", body, terra); A.make_collider(h, pp, .0004)
        rim = _ring_pts(RIM[0], 40, bz1) + _ring_pts(RIM[0], 40, rz1)
        h = A.hull(Pn + "/Rim", rim, terra); A.make_collider(h, pp, .0004)
        A.prism(Pn + "/Soil", (0.0, 0.0, rz1 - 0.010), RIM[0] - 0.006, 0.002, soil, 32)
        for m in range(7):                                             # basil (visual)
            a = 2 * math.pi * m / 7 + 0.3 * k
            A.prism(Pn + f"/Stem{m}", (0.012 * math.cos(a), 0.012 * math.sin(a), rz1 + 0.030), 0.002, 0.070, stem, 6)
            A.box(Pn + f"/Leaf{m}", (0.030 * math.cos(a), 0.030 * math.sin(a), rz1 + 0.055 + 0.008 * (m % 3)), (0.036, 0.022, 0.002), leaf, .001)
    # the key (under one pot, inside its foot ring)
    ky = spec["key"]; K = PARTS["key"]; kx, kyy = ky["xy"]
    S._rigid(A, K, (kx, kyy, zf), float(ky["yaw_deg"]), KEY_MASS)
    brass = A.mat("KeyBrass", (.78, .62, .25), .3, .9); pk = A.pmat("key_brass", KEY_MU, KEY_MU - 0.05)
    L, T, TB = KEY
    tag = A.mat("KeyTagWood", (.80, .62, .38), .7)
    for n_, c_, s_, m_ in (("Tag", (-L / 2 + 0.020, 0.0, TB / 2), (0.040, 0.024, TB), tag), ("Blade", (L / 2 - 0.0155, 0.0, T / 2), (0.031, 0.008, T), brass)):
        A.box(K + "/" + n_, c_, s_, m_, .0015 if n_ == "Tag" else .0005)
        A.collider_box(K + "/" + n_ + "Col", c_, s_, pk, .0002)
    A.box(K + "/Ring", (-L / 2 + 0.041, 0.0, TB / 2), (0.004, 0.012, 0.004), brass, .0005)
    A.box(K + "/TagText", (-L / 2 + 0.020, 0.0, TB + 0.0001), (0.024, 0.010, 0.0002), A.mat("TagInk", (.25, .15, .08), .6), .0001)
    # the key bowl
    g = spec["bowl"]; gx, gy = g["center_xy"]; ceramic = A.mat("BowlBlue", (.25, .40, .70), .35); pg = A.pmat("bowl", .5, .45)
    G = ROOT + "/Bowl"
    A.prism(G + "/Floor", (gx, gy, BT + 0.002), BOWL[0] + 0.004, 0.004, ceramic, 40)
    A.collider_box(G + "/FloorCol", (gx, gy, BT + 0.002), (2 * BOWL[0] + 0.008, 2 * BOWL[0] + 0.008, 0.004), pg, .0003)
    n = 24; half = math.pi / n
    for s_ in range(n):
        a = 2 * math.pi * s_ / n; pts = []
        for da in (-half, half):
            for rr in (BOWL[0] / math.cos(half), (BOWL[0] + 0.005) / math.cos(half)):
                for z in (BT + 0.004, BT + 0.004 + BOWL[1]):
                    pts.append([gx + rr * math.cos(a + da), gy + rr * math.sin(a + da), z])
        h = A.hull(f"{G}/Rim{s_:02d}", pts, ceramic); A.make_collider(h, pg, .0003)
    return {"box": P, "pots": [PARTS["pot%d" % k] for k in range(3)], "key": K, "bowl": G}


def post_build(H, spec):
    """No declared mechanisms."""
    return {}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Box/" in p: return "window box"
    if "/Bowl/" in p: return "bowl"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(st):
    R = _R(st["quat_wxyz"]); return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def revealed(env):
    """Has the pot over the key been lifted 30 mm or moved 70 mm (or the key moved)? Latched."""
    st = getattr(env, "_kp", None)
    if st is not None and st.get("revealed"):
        return True
    sp = env.spec; k = sp["key"]["under"]; ps = env.part_state("pot%d" % k); p = np.asarray(ps["pos"], float)
    x0, y0 = sp["pots"][k]["xy"]; ks = np.asarray(env.part_state("key")["pos"], float)
    return bool(p[2] - sp["box"]["floor_z"] > REVEAL_UP or math.hypot(p[0] - x0, p[1] - y0) > REVEAL_MOVE
                or math.hypot(ks[0] - sp["key"]["xy"][0], ks[1] - sp["key"]["xy"][1]) > 0.02)


def extra_state(env):
    """30 Hz, for each pot k: pot{k}_dx_mm, pot{k}_dy_mm (its middle from where it stood), pot{k}_up_mm (its foot above
    the window box's floor), pot{k}_tilt_deg; key_bowl_r_mm (the key's middle from the bowl's middle), key_bowl_up_mm
    (its underside above the bowl's floor), key_moved_mm (from where it lay), key_tilt_deg, key_revealed. Events:
    pot_lifted (any pot 20 mm up), key_revealed, key_in_bowl."""
    st = getattr(env, "_kp", None)
    if st is None:
        st = env._kp = {"lifted": False, "revealed": False, "in": False}
    sp = env.spec; zf = sp["box"]["floor_z"]; out = {}
    for k in range(3):
        ps = env.part_state("pot%d" % k); p = np.asarray(ps["pos"], float); x0, y0 = sp["pots"][k]["xy"]
        out.update({f"pot{k}_dx_mm": round(1000 * (p[0] - x0), 2), f"pot{k}_dy_mm": round(1000 * (p[1] - y0), 2),
                    f"pot{k}_up_mm": round(1000 * (p[2] - zf), 2), f"pot{k}_tilt_deg": round(_tilt(ps), 2)})
        if not st["lifted"] and p[2] - zf > 0.020:
            st["lifted"] = True
            env.event("pot_lifted", pot=k, label="a herb pot is lifted")
    if not st["revealed"] and revealed(env):
        st["revealed"] = True
        env.event("key_revealed", label="the key is in sight")
    ks = env.part_state("key"); kp = np.asarray(ks["pos"], float); g = sp["bowl"]
    r = math.hypot(kp[0] - g["center_xy"][0], kp[1] - g["center_xy"][1]); up = kp[2] - g["floor_z"]
    if not st["in"] and r < 0.035 and -0.002 < up < 0.010:
        st["in"] = True
        env.event("key_in_bowl", label="the key is in the bowl")
    out.update({"key_bowl_r_mm": round(1000 * r, 2), "key_bowl_up_mm": round(1000 * up, 2),
                "key_moved_mm": round(1000 * math.hypot(kp[0] - sp["key"]["xy"][0], kp[1] - sp["key"]["xy"][1]), 2),
                "key_tilt_deg": round(_tilt(ks), 2), "key_revealed": bool(st["revealed"])})
    return out


def audit_extra(env):
    return {"declared_joint_changes": [], "note": "no declared mechanisms; the pots and the key are free rigid bodies. No pose writes."}


def hud(env):
    try:
        ups = [float(env.part_state("pot%d" % k)["pos"][2]) - env.spec["box"]["floor_z"] for k in range(3)]
        return "Measured: pots up " + " / ".join(f"{1000 * u:.0f}" for u in ups) + " mm"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["box"]; g = sp["bowl"]; objs = {}
    for k in range(3):
        st = env.part_state("pot%d" % k)
        objs["pot%d" % k] = {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "home_xy": sp["pots"][k]["xy"],
                             "foot_r_m": [FOOT[0], FOOT[1]], "foot_h_m": FOOT[2], "body_r_m": [BODY[0], BODY[1]], "body_h_m": BODY[2],
                             "rim_r_m": RIM[0], "rim_h_m": RIM[1], "friction": POT_MU,
                             "note": "pos = the middle of the foot ring's underside; home_xy = where it stood; what it weighs is not reported"}
    if revealed(env):
        ks = env.part_state("key")
        objs["key"] = {"pos": np.round(ks["pos"], 5).tolist(), "quat_wxyz": np.round(ks["quat_wxyz"], 5).tolist(), "length_m": KEY[0],
                       "blade_m": [0.031, 0.008, KEY[1]], "tag_m": [0.040, 0.024, KEY[2]], "mass_kg": KEY_MASS,
                       "note": "pos = the middle of its underside; its length along its x, the wooden tag at -x (its middle 15.5 mm "
                               "from pos), the blade at +x"}
    else:
        objs["key"] = {"note": "not in sight: it is under one of the pots"}
    fx = {"window_box": {"center_xy": b["center_xy"], "inner_m": list(BOX_IN), "floor_z": b["floor_z"], "wall_top_z": b["wall_top_z"], "wall_m": BOX_WALL},
          "key_bowl": {"center_xy": g["center_xy"], "r_m": BOWL[0], "floor_z": g["floor_z"], "rim_z": g["rim_z"]},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    b = env.spec["box"]; return np.array([b["center_xy"][0], b["center_xy"][1], b["floor_z"] + 0.03])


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


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "box_top": ((0.30, 0.0, BT + 0.55), (0.47, 0.0, BT + 0.06), 30.0),
        "box_low": ((0.20, -0.10, BT + 0.06), (0.47, 0.0, BT + 0.02), 30.0),
        "bowl": ((0.16, 0.14, BT + 0.30), (0.30, 0.37, BT + 0.01), 30.0),
    }

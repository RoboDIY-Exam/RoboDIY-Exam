"""Scene module of the RoboDIY Exam task gear-onto-the-keyed-shaft.

Slide the spur gear onto the keyed shaft of the gearbox, all the way down to the shaft's shoulder.

A maintenance bay in a warehouse (the bay and the fitter's bench of the bushing task). On the bench stands a cast-iron
bearing block (120 x 90 x 60 mm, bolted down); from it a steel output shaft (25 mm across) stands up 32 mm above a
40 mm shoulder, its top chamfered. A key (6 mm wide, standing 4 mm proud of the shaft) runs up the shaft from the
shoulder to 3 mm below its top; which way it faces is not reported. A steel spur gear (96 mm across its teeth, 12 mm
thick, 0.55 kg) lies flat on the bench: its bore (27.2 mm) has two keyways (8.4 mm wide at the bore, 180 deg apart); it
slides down the shaft only with a keyway lined up on the key. The gear is wider than the stock fingers open (80 mm), and
the closed fingertips do not fit its bore.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a part can touch is
a real PhysX collider (bench, bearing block, shoulder, shaft with its chamfer, key; the gear: rings of convex sectors
around its bore and keyways, out to its tooth tips); the bay around is visual only. The bearing block and the shaft are
static; the gear is a free rigid body. No declared joints.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "gear-onto-the-keyed-shaft"
TITLE = "Slide the gear onto the keyed shaft"
GOAL = "Slide the spur gear onto the keyed shaft of the gearbox, all the way down to the shaft's shoulder."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 28000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the key's angle on the shaft is not reported"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: which way the shaft's key faces."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.45), (0.44, -0.05, 0.86), 30.0)
PIP_OFF = (0.14, -0.18, 0.12)
PIP_FOCAL = 45.0
PARTS = {"gear": ROOT + "/Gear"}
SEALABLE = {"gear": True}
DECLARED_JOINTS = []                          # no declared mechanism: the key and the keyways are plain colliders
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BLOCK = (0.120, 0.090, 0.060)                 # bearing block: x, y, height
SHOULDER_R, SHOULDER_H = 0.020, 0.005         # the shaft's shoulder (on the block's top)
SHAFT_R, SHAFT_L, CHAMFER = 0.0125, 0.032, 0.002
KEY_W, KEY_R0, KEY_R1, KEY_TOP_GAP = 0.006, 0.0105, 0.0165, 0.003   # key: width, inner/outer radius, below the shaft top
GEAR_RT, GEAR_RR, GEAR_T, TEETH = 0.048, 0.0440, 0.012, 40          # gear: tip and root radius, thickness, teeth
GEAR_RB, KEYWAY_HALF_DEG, KEYWAY_R = 0.0136, 18.0, 0.0175           # bore radius; keyway half-angle and bottom radius
GEAR_MASS = 0.55
GEAR_I = (3.2e-4, 3.2e-4, 6.2e-4)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by, byaw = 0.50 + j(0.020), 0.06 + j(0.030), j(15.0)
    key_deg = float(rng.uniform(0.0, 360.0))  # hidden
    gx, gy, gyaw = 0.40 + j(0.020), -0.22 + j(0.030), float(rng.uniform(0.0, 180.0))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    sh_top = BT + BLOCK[2] + SHOULDER_H
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": sh_top + SHAFT_L + 0.05,
        "block": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 3), "size": list(BLOCK), "top_z": round(BT + BLOCK[2], 5)},
        "shaft": {"center_xy": r5([bx, by]), "radius": SHAFT_R, "shoulder_top_z": round(sh_top, 5), "top_z": round(sh_top + SHAFT_L, 5),
                  "chamfer": CHAMFER, "shoulder_radius": SHOULDER_R},
        "key": {"angle_deg": round(key_deg, 3), "width": KEY_W, "r_out": KEY_R1, "top_z": round(sh_top + SHAFT_L - KEY_TOP_GAP, 5)},
        "gear": {"center_xy": r5([gx, gy]), "yaw_deg": round(gyaw, 3), "tip_radius": GEAR_RT, "bore_radius": GEAR_RB,
                 "thickness": GEAR_T, "mass": GEAR_MASS, "mu": 0.5, "keyway_local_deg": [0.0, 180.0]},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["key.angle_deg (which way the shaft's key faces)"],
    }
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
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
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
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.50..0.72; the tool station stands beyond its -y end): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the robot on a riser plate."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    dark = A.mat("BenchDark", (.06, .06, .07), .6)
    x0, x1, y0, y1 = -0.34, 0.80, -0.50, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.62, 0.58
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _tooth_r(a_deg):
    """The gear's outer profile: 40 trapezoid teeth (root 44 mm, tips 48 mm)."""
    p = 360.0 / TEETH; u = (a_deg % p) / p
    if u < 0.15 or u >= 0.85: return GEAR_RR
    if u < 0.32: return GEAR_RR + (GEAR_RT - GEAR_RR) * (u - 0.15) / 0.17
    if u < 0.68: return GEAR_RT
    return GEAR_RT - (GEAR_RT - GEAR_RR) * (u - 0.68) / 0.17


def _keyway(a_deg):
    d = min(abs((a_deg - k + 180.0) % 360.0 - 180.0) for k in (0.0, 180.0))
    return d < KEYWAY_HALF_DEG


def _bore_r(a_deg):
    return KEYWAY_R if _keyway(a_deg) else GEAR_RB


def _profile_mesh(A, path, r_out, r_in, z0, z1, mat, n=720):
    """Visual prism between an inner and an outer polar profile (radius functions of the angle in degrees)."""
    pts, faces = [], []
    for k in range(n):
        a = 360.0 * k / n; c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        ro, ri = r_out(a), r_in(a)
        for z in (z0, z1):
            pts.append([ro * c, ro * s, z]); pts.append([ri * c, ri * s, z])
    for k in range(n):
        q = (k + 1) % n
        o0k, i0k, o1k, i1k = 4 * k, 4 * k + 1, 4 * k + 2, 4 * k + 3
        o0q, i0q, o1q, i1q = 4 * q, 4 * q + 1, 4 * q + 2, 4 * q + 3
        faces += [[o1k, o1q, i1q, i1k], [o0q, o0k, i0k, i0q], [o0k, o0q, o1q, o1k], [i0q, i0k, i1k, i1q]]
    return A.mesh(path, pts, faces, mat, double=True)


def add_task(A, spec):
    bl = spec["block"]; bx, by = bl["center_xy"]; byaw = bl["yaw_deg"]; BX, BY, BZ = BLOCK
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    steel = A.mat("ShaftSteel", (.62, .63, .64), .25, .95)
    oxide = A.mat("KeyBlackOxide", (.08, .08, .09), .35, .8)
    bolt = A.mat("BoltBlack", (.05, .05, .055), .4, .7)
    pm_c = A.pmat("cast_iron", .35, .3); pm_s = A.pmat("shaft_steel", .4, .35)
    PB = ROOT + "/Block"
    A.xform(PB, (bx, by, BT), byaw)
    A.box(PB + "/Body", (0, 0, BZ / 2), (BX, BY, BZ), cast, .006)
    A.collider_box(PB + "/Col", (0, 0, BZ / 2), (BX, BY, BZ), pm_c)
    A.prism(PB + "/Boss", (0, 0, BZ + 0.0005), 0.034, 0.001, A.mat("MachinedIron", (.52, .54, .55), .28, .9), 48)
    for sx in (-1, 1):
        A.box(PB + f"/Foot{sx + 1}", (sx * (BX / 2 + 0.014), 0, 0.007), (0.028, BY * 0.7, 0.014), cast, .003)
        for sy in (-1, 1):
            A.prism(PB + f"/Bolt{sx + 1}{sy + 1}", (sx * (BX / 2 + 0.014), sy * 0.020, 0.018), 0.0065, 0.008, bolt, 6)
    # the shoulder, the shaft (chamfered top) and the key: static colliders around the shaft's axis
    sh = spec["shaft"]; z_sh = sh["shoulder_top_z"]; z_top = sh["top_z"]
    PS = ROOT + "/Shaft"
    A.xform(PS, (bx, by, 0.0), 0.0)
    for nm_, c, r, h, rt, n in [("Shoulder", (0, 0, z_sh - SHOULDER_H / 2), SHOULDER_R, SHOULDER_H, None, 48),
                                ("Body", (0, 0, (z_sh + z_top - CHAMFER) / 2), SHAFT_R, z_top - CHAMFER - z_sh, None, 32),
                                ("Chamfer", (0, 0, z_top - CHAMFER / 2), SHAFT_R, CHAMFER, SHAFT_R - CHAMFER, 32)]:
        p = A.prism(PS + "/" + nm_, c, r, h, steel, n, r_top=rt)
        A.make_collider(p, pm_s, .0005)
    k = spec["key"]; PK = PS + "/Key"
    A.xform(PK, (0, 0, 0), k["angle_deg"])
    kc, kl = (KEY_R0 + KEY_R1) / 2, k["top_z"] - z_sh
    A.box(PK + "/Body", (kc, 0, z_sh + kl / 2), (KEY_R1 - KEY_R0, KEY_W, kl), oxide, .0006)
    A.collider_box(PK + "/Col", (kc, 0, z_sh + kl / 2), (KEY_R1 - KEY_R0, KEY_W, kl), pm_s, .0005)
    # the gear: a free steel body on the bench; colliders = sectors around the bore (none at the keyways) out to the tooth
    # tips, and the keyways' bottoms
    g = spec["gear"]; gx, gy = g["center_xy"]
    prim = S.rigid(A, PARTS["gear"], (gx, gy, BT), g["yaw_deg"], g["mass"])
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(*GEAR_I))
    gsteel = A.mat("GearSteel", (.55, .56, .58), .3, .95)
    _profile_mesh(A, PARTS["gear"] + "/Body", _tooth_r, _bore_r, 0.0, GEAR_T, gsteel)
    pm_g = A.pmat("gear_steel", g["mu"], g["mu"] - .1)
    S.ring_colliders(A, PARTS["gear"] + "/Col/Bore", (0.0, 0.0), GEAR_RB, GEAR_RT, 0.0, GEAR_T, pm_g, n=40, skip=_keyway, phase=4.5)
    S.ring_colliders(A, PARTS["gear"] + "/Col/Keyways", (0.0, 0.0), KEYWAY_R, GEAR_RT, 0.0, GEAR_T, pm_g, n=40,
                     skip=lambda a: not _keyway(a), phase=4.5)
    return {"block": PB, "shaft": PS, "key": PK, "gear": PARTS["gear"]}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Block" in p: return "bearing_block"
    if "/Shaft/Key" in p: return "key"
    if "/Shaft" in p: return "shaft"
    if "/Bench/" in p: return "bench"
    return None


def _gear_rel(env):
    """The gear's underside above the shoulder (mm) and its centre's distance from the shaft's axis (mm)."""
    s = env.part_state("gear"); p = np.asarray(s["pos"], float); sh = env.spec["shaft"]
    return 1000.0 * (p[2] - sh["shoulder_top_z"]), 1000.0 * math.hypot(p[0] - sh["center_xy"][0], p[1] - sh["center_xy"][1])


def extra_state(env):
    """30 Hz: the gear's underside above the shoulder (gear_above_shoulder_mm) and its centre's distance from the shaft's
    axis (gear_off_axis_mm)."""
    up, off = _gear_rel(env)
    return {"gear_above_shoulder_mm": round(up, 2), "gear_off_axis_mm": round(off, 2)}


def hud(env):
    try:
        up, off = _gear_rel(env)
        return f"Measured: gear {up:+.1f} mm above the shoulder, {off:.1f} mm off the shaft's axis"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = sp["gear"]; bl = sp["block"]; sh = sp["shaft"]; k = sp["key"]
    st = env.part_state("gear")
    objs = {"gear": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                     "tip_diameter_m": 2 * GEAR_RT, "root_diameter_m": 2 * GEAR_RR, "thickness_m": GEAR_T, "bore_diameter_m": 2 * GEAR_RB,
                     "mass_kg": g["mass"], "keyway_local_deg": list(g["keyway_local_deg"]), "keyway_width_at_bore_m": 0.0084,
                     "keyway_depth_m": KEYWAY_R - GEAR_RB,
                     "note": "pos = the centre of the gear's underside; its two keyways cut its bore at the local angles listed "
                             "(about its z axis, from its local x axis)"}}
    fx = {"bearing_block": {"center_xy": bl["center_xy"], "yaw_deg": bl["yaw_deg"], "size_m": list(BLOCK), "top_z": bl["top_z"],
                            "note": "cast iron, bolted to the bench (it does not move)"},
          "shaft": {"center_xy": sh["center_xy"], "diameter_m": 2 * SHAFT_R, "shoulder_top_z": sh["shoulder_top_z"], "top_z": sh["top_z"],
                    "top_chamfer_m": CHAMFER, "shoulder_diameter_m": 2 * SHOULDER_R,
                    "note": "vertical, fixed; the gear is home when it sits on the shoulder"},
          "key": {"width_m": KEY_W, "stands_proud_m": KEY_R1 - SHAFT_R, "top_z": k["top_z"],
                  "note": "runs up the shaft from the shoulder; which way it faces is not reported"},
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    t = BT + BLOCK[2] + SHOULDER_H + SHAFT_L
    return {
        "overview": MAIN_CAM,
        "shaft": ((0.66, -0.10, t + 0.25), (0.50, 0.06, t - 0.01), 26.0),     # from above, onto the shaft and its key
        "bench": ((0.60, -0.45, BT + 0.40), (0.40, -0.22, BT), 26.0),        # the gear on the bench
    }

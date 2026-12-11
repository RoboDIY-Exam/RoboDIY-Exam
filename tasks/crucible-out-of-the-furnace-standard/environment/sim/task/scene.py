"""Scene module of the RoboDIY Exam task crucible-out-of-the-furnace.

Take the crucible out of the hot pot furnace and set it down on the ceramic tile, upright.

A molecular-biology lab. On the bench stands a top-loading pot furnace, its lid swung open: a squat drum 260 mm across
and 260 mm tall, down whose middle runs a glowing well 120 mm across. On the well's floor stands a porcelain crucible
with a melt in it (a flared body 32 to 44 mm across and 45 mm tall under a flat flange 60 mm across, 3 mm thick;
0.18 kg). How deep the well is (its floor 120 to 150 mm below the furnace's top) is not reported. Beside the furnace a
ceramic tile lies on the bench. The well is hot: nothing of the robot itself may touch the furnace, only a tool may go
in, and the stock fingers (47 mm below the hand) cannot reach the crucible without the hand going in.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the
crucible can touch is a real PhysX collider (the bench; the furnace: its base under the well's floor and 24 sectors of
wall round the well; the tile: static; the crucible: its body and its flange, a rigid body); the lab is visual only. No
declared joints.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "crucible-out-of-the-furnace"
TITLE = "Crucible out of the furnace"
GOAL = "Take the crucible out of the hot pot furnace and set it down on the ceramic tile, upright."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 102000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · how deep the furnace's well is is not reported"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how deep the furnace's well is."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -0.95, 1.40), (0.45, -0.02, 0.95), 30.0)
PIP_OFF = (0.10, -0.16, 0.06)
PIP_FOCAL = 45.0
PARTS = {"crucible": ROOT + "/Crucible"}
SEALABLE = {"crucible": False}
DECLARED_JOINTS = []                          # no declared mechanism
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

FURN_R, FURN_H = 0.130, 0.260                 # the pot furnace: radius, tall (its top above the bench)
WELL_R = 0.060                                # its well
CR_RB, CR_RT, CR_H = 0.016, 0.022, 0.045      # the crucible's body: radius at its foot, at its top, tall (below the flange)
FL_R, FL_T = 0.030, 0.003                     # its flange: radius, thick
CR_MASS, CR_MU = 0.18, 0.45
DEPTH = (0.120, 0.150)                        # the well's floor this far below the furnace's top (hidden)
TILE = (0.100, 0.100, 0.010)
TOL = {"tilt_deg": 5.0, "up_mm": 1.0, "spill_deg": 15.0}


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    fx, fy = 0.52 + j(0.010), 0.10 + j(0.010)                             # the furnace
    depth = float(rng.uniform(*DEPTH))                                    # hidden
    cx, cy = j(0.003), j(0.003)                                           # the crucible's offset in the well
    tx, ty = 0.40 + j(0.012), -0.22 + j(0.012)                            # the tile
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + FURN_H; floor = top - depth
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(top + 0.06, 5),
        "furnace": {"center_xy": r5([fx, fy]), "r": FURN_R, "top_z": round(top, 5), "well_r": WELL_R, "floor_z": round(floor, 5),
                    "depth_m": round(depth, 5)},
        "crucible": {"pos": r5([fx + cx, fy + cy, floor + (CR_H + FL_T) / 2])},
        "tile": {"center_xy": r5([tx, ty]), "top_z": round(BT + TILE[2], 5), "size": list(TILE)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["furnace.depth_m (how deep the well is: where its floor and the crucible stand)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    a benchtop centrifuge and a pipette stand. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2, opacity=None), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # centrifuge (right corner of the bench) and pipette stand (left corner): visual only
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _frustum(r0, r1, z0, z1, n=32, cx=0.0, cy=0.0):
    return [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, n, endpoint=False) for r, z in ((r0, z0), (r1, z1))]


def _slab(A, path, c, sz, look, pm):
    A.box(path, c, sz, look, .003)
    A.collider_box(path + "Col", c, sz, pm)


def add_task(A, spec):
    """The pot furnace (static: its base under the well's floor, 24 sectors of wall round the well), its lid (open,
    visual), the ceramic tile (static), the crucible (a rigid body: its body and its flange)."""
    f = spec["furnace"]; fx, fy = f["center_xy"]; top = f["top_z"]; floor = f["floor_z"]
    P = ROOT + "/Furnace"; pm = A.pmat("furnace_brick", .55, .5)
    shell = A.mat("FurnaceShell", (.80, .82, .84), .45, .3); brick = A.mat("FurnaceBrick", (.86, .78, .66), .9)
    glow = A.mat("WellGlow", (.9, .4, .1), .8, 0, emissive=(9.0, 2.6, 0.5))
    _hull(A, P + "/BaseCol", _frustum(FURN_R, FURN_R, BT, floor, 32, fx, fy), pm=pm)
    A.prism(P + "/Base", (fx, fy, (BT + floor) / 2), FURN_R, floor - BT, shell, 64)
    n = 24; rin = WELL_R / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        pts = [[fx + r * math.cos(a), fy + r * math.sin(a), z] for a in (a0, a1) for r in (rin, FURN_R) for z in (floor, top)]
        _hull(A, P + f"/WallCol{k:02d}", pts, pm=pm); _hull(A, P + f"/Wall{k:02d}", pts, shell)
        lin = [[fx + r * math.cos(a), fy + r * math.sin(a), z] for a in (a0, a1) for r in (rin - 0.0004, rin + 0.004) for z in (floor, top - 0.012)]
        _hull(A, P + f"/Lining{k:02d}", lin, glow)
    A.prism(P + "/Floor", (fx, fy, floor + 0.0005), WELL_R - 0.001, 0.001, brick, 48)
    A.prism(P + "/Rim", (fx, fy, top + 0.0006), FURN_R - 0.002, 0.0012, A.mat("FurnaceRim", (.25, .26, .28), .4, .6), 64)
    A.prism(P + "/RimHole", (fx, fy, top + 0.0013), WELL_R + 0.004, 0.0004, A.mat("RimDark", (.06, .05, .05), .8), 48)
    A.box(P + "/Panel", (fx - FURN_R - 0.004, fy, BT + 0.08), (0.008, 0.10, 0.10), A.mat("FurnacePanel", (.12, .13, .15), .4), .002)
    A.box(P + "/Display", (fx - FURN_R - 0.0085, fy, BT + 0.10), (0.001, 0.05, 0.022), A.mat("FurnaceLED", (.2, .05, .02), .3, 0, emissive=(6., .8, .2)), .0005)
    A.prism(P + "/Lid", (fx + 0.03, fy + FURN_R + 0.02, top + 0.08), FURN_R - 0.01, 0.04, shell, 48, axis="Y")   # swung open, standing behind
    # the tile
    t = spec["tile"]; tx, ty = t["center_xy"]
    _slab(A, ROOT + "/Tile", (tx, ty, BT + TILE[2] / 2), TILE, A.mat("TileCeramic", (.92, .91, .88), .4), A.pmat("tile", .55, .5))
    # the crucible
    c = spec["crucible"]; C = PARTS["crucible"]
    S._rigid(A, C, tuple(float(v) for v in c["pos"]), 0.0, CR_MASS)
    pmc = A.pmat("porcelain", CR_MU, CR_MU - 0.05); h = (CR_H + FL_T) / 2
    porcelain = A.mat("Porcelain", (.95, .95, .93), .25); melt = A.mat("Melt", (.9, .45, .1), .4, 0, emissive=(4.0, 1.2, 0.2))
    _hull(A, C + "/BodyCol", _frustum(CR_RB, CR_RT, -h, h - FL_T), pm=pmc)
    _hull(A, C + "/FlangeCol", _frustum(FL_R, FL_R, h - FL_T, h), pm=pmc)
    _hull(A, C + "/Body", _frustum(CR_RB, CR_RT, -h, h - FL_T, 48), porcelain)
    _hull(A, C + "/Flange", _frustum(FL_R, FL_R, h - FL_T, h, 48), porcelain)
    A.prism(C + "/MeltTop", (0.0, 0.0, h + 0.0002), CR_RT - 0.004, 0.0004, melt, 32)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(C)).CreateAngularDampingAttr(0.5)
    return {"furnace": P, "crucible": C}


def post_build(H, spec):
    return {}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))





# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Furnace/" in p: return "furnace"
    if "/Tile" in p: return "tile"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cr_geom(spec, st):
    """The crucible: its foot's middle (world), its tilt (deg), whether it is in the furnace (its foot below the
    furnace's top, within the well), its foot above the tile's top (m) and off the tile's middle (m)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); foot = c - R[:, 2] * (CR_H + FL_T) / 2
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    f = spec["furnace"]; t = spec["tile"]
    inside = bool(math.hypot(c[0] - f["center_xy"][0], c[1] - f["center_xy"][1]) < WELL_R and foot[2] < f["top_z"])
    return {"foot": foot, "tilt": tilt, "inside": inside, "up": float(foot[2] - t["top_z"]),
            "off": float(max(abs(foot[0] - t["center_xy"][0]), abs(foot[1] - t["center_xy"][1])))}


def extra_state(env):
    """30 Hz: cr_lifted (latched: its foot rose 4 mm off the well's floor), cr_out (latched: it came up out of the
    well, its foot above the furnace's top), cr_tilt_deg, cr_tilt_max_deg,
    cr_up_mm (its foot above the tile's top), cr_off_mm (its foot's middle off the tile's middle, the larger of x and
    y), cr_low_z. Events: crucible_lifted, crucible_out, crucible_on_tile."""
    st = getattr(env, "_cr", None)
    if st is None:
        st = env._cr = {"out": False, "lifted": False, "on": False, "tmax": 0.0}
    sp = env.spec; g = cr_geom(sp, env.part_state("crucible"))
    st["tmax"] = max(st["tmax"], g["tilt"])
    if not st["lifted"] and g["foot"][2] > sp["furnace"]["floor_z"] + 0.004:
        st["lifted"] = True
        env.event("crucible_lifted", label="the crucible is off the well's floor")
    if not st["out"] and not g["inside"]:
        st["out"] = True
        env.event("crucible_out", label="the crucible is out of the furnace")
    if not st["on"] and abs(g["up"]) < 0.001 and g["off"] < TILE[0] / 2 - 0.02 and g["tilt"] < TOL["tilt_deg"]:
        st["on"] = True
        env.event("crucible_on_tile", label="the crucible stands on the tile")
    return {"cr_lifted": bool(st["lifted"]), "cr_out": bool(st["out"]), "cr_tilt_deg": round(g["tilt"], 3), "cr_tilt_max_deg": round(st["tmax"], 3),
            "cr_up_mm": round(1000 * g["up"], 3), "cr_off_mm": round(1000 * g["off"], 2), "cr_low_z": round(float(g["foot"][2]), 5)}


def audit_extra(env):
    return {"declared_joint_changes": [], "note": "no declared joints: the furnace and the tile are static colliders, the crucible a free "
                                                  "rigid body. No pose writes to parts."}


def hud(env):
    try:
        g = cr_geom(env.spec, env.part_state("crucible"))
        where = "in the furnace" if g["inside"] else f"{1000 * g['up']:+.0f} mm above the tile"
        return f"Measured: crucible {where} · tilt {g['tilt']:.1f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("crucible"); g = cr_geom(sp, st); c = np.asarray(st["pos"], float)
    ob = {"quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "tilt_deg": round(g["tilt"], 3), "in_furnace": g["inside"],
          "body_r_m": [CR_RB, CR_RT], "body_tall_m": CR_H, "flange_r_m": FL_R, "flange_thick_m": FL_T, "mass_kg": CR_MASS,
          "friction": CR_MU,
          "note": "pos = its middle (half its height, flange included, above its foot); while it is in the furnace its z "
                  "(how deep it stands) is not reported: x and y are"}
    if g["inside"]:
        ob["pos_xy"] = [round(float(c[0]), 5), round(float(c[1]), 5)]
    else:
        ob["pos"] = np.round(c, 5).tolist(); ob["foot_xyz"] = np.round(g["foot"], 5).tolist()
    f = sp["furnace"]; t = sp["tile"]
    fx = {"furnace": {"center_xy": f["center_xy"], "r_m": FURN_R, "top_z": f["top_z"], "well_r_m": WELL_R,
                      "note": "how deep the well is (where its floor is) is not reported"},
          "tile": {"center_xy": t["center_xy"], "top_z": t["top_z"], "size_m": t["size"]},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": {"crucible": ob}, "fixtures": fx}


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
    f = env.spec["furnace"]
    return np.array([f["center_xy"][0], f["center_xy"][1], f["top_z"]])


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    top = BT + FURN_H
    return {
        "overview": MAIN_CAM,
        "furnace": ((0.30, -0.10, top + 0.25), (0.52, 0.10, top), 30.0),            # from in front and above, onto the well
        "tile": ((0.40, -0.50, BT + 0.25), (0.40, -0.22, BT + 0.01), 34.0),          # the tile
    }

"""Scene module of the RoboDIY Exam task the-full-cryo-box.

Of the three cryo boxes, put the one that holds the samples into the dry-ice shipper.

A molecular-biology lab. Three cardboard cryo boxes (133 x 133 x 52 mm, their ribbed lids 139 mm across, 3 mm over the
boxes all round, their skirts 8 mm deep) stand in a row on the bench, 40 mm apart; they look the same, but only one holds its 81 tubes of samples (hidden: which one; it weighs 0.50-0.62
kg, the others 0.13-0.16 kg). They are wider than the stock fingers open (80 mm) whichever way they are taken, and
nothing on them sticks out. A dry-ice shipper (an insulated box, inside 160 x 160 mm and 90 mm deep, its walls 30 mm
thick) stands open on the bench to the left.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a box can
touch is a real PhysX collider (the bench, the shipper: static; the three boxes: rigid bodies); the room around is
visual only. No declared mechanisms.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "the-full-cryo-box"
TITLE = "The full cryo box"
GOAL = "Of the three cryo boxes, put the one that holds the samples into the dry-ice shipper."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 86000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · which box is full is hidden"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: which cryo box holds the samples."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.75, 1.45), (0.45, 0.02, 0.90), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 40.0
PARTS = {"box0": ROOT + "/Box0", "box1": ROOT + "/Box1", "box2": ROOT + "/Box2"}
SEALABLE = {"box0": False, "box1": False, "box2": False}
DECLARED_JOINTS = []
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

BOX = (0.133, 0.133, 0.052)                   # a cryo box: x, y, height (with its lid)
LID = (0.139, 0.008)                          # its lid: across (3 mm over the box all round), its skirt's height
GAP = 0.040                                   # between the boxes
FULL = (0.50, 0.62)                           # the full box's mass (kg; hidden)
EMPTY = (0.13, 0.16)                          # the others' (kg; hidden)
BOX_MU = 0.45
SHIP = (0.220, 0.220, 0.110, 0.030, 0.020)    # the shipper: outside x, y, height, wall, floor


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx = 0.44 + j(0.010); y0 = -0.205 + j(0.010)
    boxes = []
    for k in range(3):
        boxes.append({"xy": [round(bx + j(0.006), 5), round(y0 + k * (BOX[1] + GAP) + j(0.004), 5)], "yaw_deg": round(j(4.0), 3)})
    sx, sy = 0.40 + j(0.010), 0.36 + j(0.010)
    full = int(rng.integers(3))                                        # hidden
    masses = [round(float(rng.uniform(*EMPTY)), 4) for _ in range(3)]
    masses[full] = round(float(rng.uniform(*FULL)), 4)                 # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    for k in range(3):
        boxes[k]["mass"] = masses[k]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + 0.25,
        "boxes": boxes, "box_size": list(BOX), "full": full,
        "shipper": {"center_xy": r5([sx, sy]), "size": list(SHIP[:3]), "inner": [SHIP[0] - 2 * SHIP[3], SHIP[1] - 2 * SHIP[3]],
                    "floor_z": round(BT + SHIP[4], 5), "top_z": round(BT + SHIP[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["full (which box holds the samples)", "boxes[*].mass"],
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
def add_task(A, spec):
    """The three cryo boxes (rigid bodies, origin = the middle of the underside: one box collider; the lid's ribs, the
    grid and the label visual; their masses differ, hidden), the dry-ice shipper (static: a floor and four walls; the
    lid leaning beside it and the dry ice visual)."""
    card = A.mat("CryoCardboard", (.78, .70, .55), .8); lid = A.mat("CryoLid", (.70, .62, .48), .75)
    label = A.mat("CryoLabel", (.93, .93, .90), .6); ink = A.mat("CryoInk", (.15, .15, .18), .5)
    pb = A.pmat("cryo_box", BOX_MU, BOX_MU - 0.05)
    Lx, Ly, Lz = BOX
    for k, b in enumerate(spec["boxes"]):
        P = PARTS["box%d" % k]; x, y = b["xy"]
        prim = S._rigid(A, P, (x, y, BT), float(b["yaw_deg"]), float(b["mass"]))
        mapi = UsdPhysics.MassAPI(prim); mapi.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, float(Lz * (0.40 if k == spec["full"] else 0.55))))
        zl = Lz - LID[1]                                               # the lid's skirt's lower edge
        A.box(P + "/Body", (0.0, 0.0, zl / 2), (Lx, Ly, zl), card, .001)
        A.box(P + "/Lid", (0.0, 0.0, zl + LID[1] / 2), (LID[0], LID[0], LID[1]), lid, .001)
        A.collider_box(P + "/BodyCol", (0.0, 0.0, zl / 2), (Lx, Ly, zl), pb, .0004)
        A.collider_box(P + "/LidCol", (0.0, 0.0, zl + LID[1] / 2), (LID[0], LID[0], LID[1]), pb, .0004)
        for r in range(5):                                             # the lid's ribs
            A.box(P + f"/Rib{r}", (-Lx / 2 + 0.022 + 0.022 * r, 0.0, Lz + 0.0006), (0.003, Ly - 0.02, 0.0012), lid, .0003)
        A.box(P + "/Label", (Lx / 2 + 0.0004, 0.0, Lz * 0.45), (0.0008, 0.07, 0.022), label, .0002)
        A.box(P + "/Ink", (Lx / 2 + 0.0009, 0.0, Lz * 0.45), (0.0004, 0.045, 0.004), ink, .0001)
    # the shipper
    sh = spec["shipper"]; sx, sy = sh["center_xy"]; X, Y, H, W, F = SHIP
    foam = A.mat("ShipperFoam", (.92, .93, .94), .85); ps = A.pmat("shipper", .5, .45)
    Sp = ROOT + "/Shipper"
    parts = [("Floor", (sx, sy, BT + F / 2), (X, Y, F)),
             ("WallXM", (sx - X / 2 + W / 2, sy, BT + H / 2), (W, Y, H)), ("WallXP", (sx + X / 2 - W / 2, sy, BT + H / 2), (W, Y, H)),
             ("WallYM", (sx, sy - Y / 2 + W / 2, BT + H / 2), (X - 2 * W, W, H)), ("WallYP", (sx, sy + Y / 2 - W / 2, BT + H / 2), (X - 2 * W, W, H))]
    for n_, c_, s_ in parts:
        A.box(Sp + "/" + n_, c_, s_, foam, .003)
        A.collider_box(Sp + "/" + n_ + "Col", c_, s_, ps, .0004)
    ice = A.mat("DryIce", (.95, .96, .98), .4, 0.0, opacity=0.8)
    for k in range(10):                                                # dry-ice pellets along the walls (visual)
        a = 2 * math.pi * k / 10
        A.box(Sp + f"/Ice{k}", (sx + 0.072 * math.cos(a), sy + 0.072 * math.sin(a), BT + F + 0.004), (0.010, 0.010, 0.008), ice, .002)
    A.box(Sp + "/LidLeaning", (sx + X / 2 + 0.02, sy, BT + 0.11), (0.03, Y, 0.22), foam, .003)
    return {"boxes": [PARTS["box%d" % k] for k in range(3)], "shipper": Sp}


def post_build(H, spec):
    """No declared mechanisms."""
    return {}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Shipper" in p: return "shipper"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def box_geom(spec, st):
    """A box: its middle from the shipper's middle, its underside above the shipper's floor and above the bench, its
    tilt, how far it is from where it stood."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); sh = spec["shipper"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    return {"dx": float(p[0] - sh["center_xy"][0]), "dy": float(p[1] - sh["center_xy"][1]), "floor": float(p[2] - sh["floor_z"]),
            "bench": float(p[2] - BT), "tilt": tilt}


def extra_state(env):
    """30 Hz, for each box k: box{k}_ship_dx_mm, box{k}_ship_dy_mm (its middle from the shipper's middle),
    box{k}_floor_mm (its underside above the shipper's floor), box{k}_up_mm (above the bench), box{k}_tilt_deg; and
    full_box (which one holds the samples: for the verifier). Events: box_lifted (any box 10 mm up), full_in_shipper."""
    st = getattr(env, "_cb", None)
    if st is None:
        st = env._cb = {"lifted": False, "in": False}
    sp = env.spec; out = {"full_box": int(sp["full"])}
    for k in range(3):
        g = box_geom(sp, env.part_state("box%d" % k))
        out.update({f"box{k}_ship_dx_mm": round(1000 * g["dx"], 2), f"box{k}_ship_dy_mm": round(1000 * g["dy"], 2),
                    f"box{k}_floor_mm": round(1000 * g["floor"], 2), f"box{k}_up_mm": round(1000 * g["bench"], 2), f"box{k}_tilt_deg": round(g["tilt"], 2)})
        if not st["lifted"] and g["bench"] > 0.010:
            st["lifted"] = True
            env.event("box_lifted", box=k, label="a cryo box is lifted")
        if k == sp["full"] and not st["in"] and abs(g["dx"]) < 0.02 and abs(g["dy"]) < 0.02 and abs(g["floor"]) < 0.005:
            st["in"] = True
            env.event("full_in_shipper", label="the full box is in the shipper")
    return out


def audit_extra(env):
    return {"declared_joint_changes": [], "note": "no declared mechanisms; the boxes are free rigid bodies (their masses hidden). No pose writes."}


def hud(env):
    try:
        ups = [box_geom(env.spec, env.part_state("box%d" % k))["bench"] for k in range(3)]
        return "Measured: boxes up " + " / ".join(f"{1000 * u:.0f}" for u in ups) + " mm"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; sh = sp["shipper"]; objs = {}
    for k in range(3):
        st = env.part_state("box%d" % k)
        objs["box%d" % k] = {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "size_m": list(BOX),
                             "lid_m": list(LID), "friction": BOX_MU,
                             "note": "pos = the middle of its underside; its lid 139 mm across (3 mm over the box all round), its skirt "
                                     "8 mm deep; the three look the same; which one holds the samples (and what each weighs) is "
                                     "not reported"}
    fx = {"shipper": {"center_xy": sh["center_xy"], "outside_m": sh["size"], "inner_m": sh["inner"], "floor_z": sh["floor_z"], "top_z": sh["top_z"],
                      "wall_m": SHIP[3]},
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
    return np.asarray(env.part_state("box1")["pos"], float) + np.array([0.0, 0.0, 0.03])


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "boxes": ((0.80, -0.05, BT + 0.40), (0.44, -0.05, BT + 0.03), 30.0),
        "shipper": ((0.40, 0.05, BT + 0.45), (0.40, 0.36, BT + 0.05), 32.0),
    }

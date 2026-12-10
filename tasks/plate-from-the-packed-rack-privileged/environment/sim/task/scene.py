"""Scene module of the RoboDIY Exam task plate-from-the-packed-rack.

Take the blue-rimmed plate out of the packed dish rack and stand it in the empty rack.

A kitchen. On the counter in front of the robot stands a dish rack packed with six side plates (180 mm across, 4 mm
thick) standing on edge, 12 mm apart: 8 mm between neighbouring plates, less than the 9 mm stock fingertips. One plate,
inside the row, has a blue rim. Beside it stands an empty rack of the same kind with 4 slots 20 mm apart. The blue-rimmed plate sits snugly in
its slot: it comes up only once the lift exceeds a hidden force (2-5 N).

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything the blue-rimmed
plate and the tools can touch is a real PhysX collider (the counter top, both racks' bases, ribs and tines, the five
other plates: static); the room around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the snug fit: a breakable D6 joint world -> plate (/World/Cell/Mech/PlateStick) that holds the plate's height and
    keeps it upright (transZ locked; rotX, rotY, rotZ locked; transX, transY free), the plate hanging 2 mm above its
    slot's floor; PhysX breaks it when its constraint force exceeds the plate's weight plus the hidden force.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "plate-from-the-packed-rack"
TITLE = "Take the blue-rimmed plate from the packed rack"
GOAL = "Take the blue-rimmed plate out of the packed dish rack and stand it in a slot of the empty rack."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 40000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the plate's snug fit = declared breakable joint (force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how snugly the plate sits in its slot."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.32), (0.44, -0.02, 0.92), 28.0)
PIP_OFF = (0.16, -0.20, 0.10)
PIP_FOCAL = 34.0
PARTS = {"plate": ROOT + "/Plate"}
SEALABLE = {"plate": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J = ROOT + "/Mech/PlateStick"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
PLATE_R, PLATE_T, PLATE_MASS = 0.090, 0.004, 0.30
N_SLOTS, PITCH = 6, 0.012                     # slots along y
BASE_T = 0.010                                # the rack's base: its slots' floor is its top
RIB_W, RIB_H = 0.003, 0.020                   # low ribs between the slots
TINE_W, TINE_H = 0.003, 0.090                 # tall tines between the slots (two per gap, at x = +-TINE_X)
TINE_X = 0.060
RACK_X = 0.200                                # the rack's length along x
HANG = 0.002
DEST_N, DEST_PITCH = 4, 0.020                 # the empty rack: 4 slots 20 mm apart (17 mm between its ribs)


def slot_ys(cy, n=N_SLOTS, pitch=PITCH):
    return [cy + (i - (n - 1) / 2) * pitch for i in range(n)]


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    ax, ay = 0.50 + j(0.015), 0.12 + j(0.025)
    k = int(rng.integers(1, N_SLOTS - 1))     # an inner slot: neighbours on both sides
    ex, ey = 0.42 + j(0.015), -0.17 + j(0.020)
    stick = float(rng.uniform(2.0, 5.0))      # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    floor = BT + BASE_T
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": floor + 2 * PLATE_R + 0.06,
        "counter": {"top_z": BT, "x": [COUNTER_X0, COUNTER_X1], "y": [COUNTER_Y0, COUNTER_Y1]},
        "rack": {"center_xy": r5([ax, ay]), "slots_y": r5(slot_ys(ay)), "floor_z": round(floor, 5), "pitch": PITCH,
                 "tine_top_z": round(floor + TINE_H, 5)},
        "plate": {"slot": k, "center": r5([ax, slot_ys(ay)[k], floor + HANG + PLATE_R]), "r": PLATE_R, "t": PLATE_T,
                  "mass": PLATE_MASS, "stick_N": round(stick, 4)},
        "dest": {"center_xy": r5([ex, ey]), "slots_y": r5(slot_ys(ey, DEST_N, DEST_PITCH)), "floor_z": round(floor, 5), "pitch": DEST_PITCH},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["plate.stick_N (how snugly the blue-rimmed plate sits)"],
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
def _disc_pts(r, t, n=32):
    """A disc about the local y axis (its faces at y = -t/2 and +t/2)."""
    return [[r * math.cos(2 * math.pi * k / n), s * t / 2, r * math.sin(2 * math.pi * k / n)] for k in range(n) for s in (-1, 1)]


def _plate_visual(A, P, rim_mat, white):
    A.hull(P + "/Body", _disc_pts(PLATE_R - 0.004, PLATE_T - 0.0004), white)
    for k in range(48):                                               # the coloured rim (visual)
        a0, a1 = 2 * math.pi * k / 48, 2 * math.pi * (k + 1) / 48
        pts = [[rr * math.cos(a), s * (PLATE_T / 2), rr * math.sin(a)] for a in (a0, a1) for rr in (PLATE_R - 0.0045, PLATE_R) for s in (-1, 1)]
        A.hull(P + f"/Rim{k:02d}", pts, rim_mat)


def _rack(A, P, cx, cy, mat, pm, n=N_SLOTS, pitch=PITCH):
    """A dish rack: a base (its top = the slots' floor), low ribs and two tall tines between the slots and outside the
    end slots; static colliders."""
    ys = slot_ys(cy, n, pitch); W = n * pitch + 0.016
    A.box(P + "/Base", (cx, cy, BT + BASE_T / 2), (RACK_X, W, BASE_T), mat, .002)
    A.collider_box(P + "/BaseCol", (cx, cy, BT + BASE_T / 2), (RACK_X, W, BASE_T), pm, .0003)
    gaps = [ys[0] - pitch / 2] + [(a + b) / 2 for a, b in zip(ys[:-1], ys[1:])] + [ys[-1] + pitch / 2]
    for g, y in enumerate(gaps):
        A.box(P + f"/Rib{g}", (cx, y, BT + BASE_T + RIB_H / 2), (RACK_X - 0.02, RIB_W, RIB_H), mat, .0006)
        A.collider_box(P + f"/Rib{g}Col", (cx, y, BT + BASE_T + RIB_H / 2), (RACK_X - 0.02, RIB_W, RIB_H), pm, .0003)
        for s in (-1, 1):
            c = (cx + s * TINE_X, y, BT + BASE_T + TINE_H / 2)
            A.box(P + f"/Tine{g}{'N' if s < 0 else 'P'}", c, (TINE_W, TINE_W, TINE_H), mat, .0006)
            A.collider_box(P + f"/Tine{g}{'N' if s < 0 else 'P'}Col", c, (TINE_W, TINE_W, TINE_H), pm, .0003)
    return ys


def add_task(A, spec):
    rk = spec["rack"]; ax, ay = rk["center_xy"]; pl = spec["plate"]; de = spec["dest"]
    rack_mat = A.mat("RackWhite", (.90, .91, .92), .35, .2); pm_rack = A.pmat("rack_coated", .4, .35)
    white = A.mat("PlateWhite", (.95, .95, .93), .2); blue = A.mat("RimBlue", (.12, .30, .70), .3); grey = A.mat("RimGrey", (.62, .64, .66), .3)
    pm_plate = A.pmat("ceramic", .5, .45)
    P = ROOT + "/Rack"
    ys = _rack(A, P, ax, ay, rack_mat, pm_rack)
    zc = BT + BASE_T + PLATE_R                                         # the other plates rest on the floor
    for k, y in enumerate(ys):
        if k == pl["slot"]:
            continue
        Q = P + f"/Plate{k}"
        A.xform(Q, (ax, y, zc), 0.0)
        _plate_visual(A, Q, grey, white)
        h = A.hull(P + f"/Plate{k}Col", [[ax + x, y + yy, zc + z] for x, yy, z in _disc_pts(PLATE_R, PLATE_T)], None)
        A.make_collider(h, pm_plate, .0003); UsdGeom.Imageable(h).MakeInvisible()
    D = ROOT + "/EmptyRack"
    _rack(A, D, de["center_xy"][0], de["center_xy"][1], rack_mat, pm_rack, DEST_N, DEST_PITCH)
    # ---- the blue-rimmed plate: a free rigid body hanging 2 mm above its slot's floor, held by the declared snug fit
    cx, cy, cz = pl["center"]
    pp = S._rigid(A, PARTS["plate"], (cx, cy, cz), 0.0, PLATE_MASS)
    PhysxSchema.PhysxRigidBodyAPI(pp).CreateEnableSpeculativeCCDAttr(True)
    I = PLATE_MASS * PLATE_R ** 2 / 4
    UsdPhysics.MassAPI(pp).CreateDiagonalInertiaAttr(Gf.Vec3f(I, 2 * I, I))
    h = A.hull(PARTS["plate"] + "/Col", _disc_pts(PLATE_R, PLATE_T), None)
    A.make_collider(h, pm_plate, .0003); UsdGeom.Imageable(h).MakeInvisible()
    _plate_visual(A, PARTS["plate"] + "/Vis", blue, white)
    return {"rack": P, "empty_rack": D, "plate": PARTS["plate"]}


def post_build(H, spec):
    """Declared mechanism: the snug fit = a breakable D6 joint world -> plate that locks the plate's height and its
    rotation (transZ 0..0; rotX, rotY, rotZ locked; transX, transY free); PhysX breaks it when its constraint force
    exceeds the plate's weight plus the hidden force."""
    stage = H["stage"]; pl = spec["plate"]; x, y, z = pl["center"]
    k = UsdPhysics.Joint.Define(stage, STICK_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["plate"])])
    kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY", "rotZ"):                               # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), float(z))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateBreakForceAttr(PLATE_MASS * 9.81 + float(pl["stick_N"])); k.CreateBreakTorqueAttr(1.0e4)   # it carries the weight
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"plate_stick": STICK_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (0.6, -1.2, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.46, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/EmptyRack" in p: return "empty rack"
    if "/Rack/Plate" in p: return "other plate"
    if "/Rack" in p: return "rack"
    if "/Bench/" in p: return "counter"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def plate_geom(spec, st):
    """The plate's lift (mm above where it hung), its bottom above the counter (mm), its tilt (deg: its face's normal
    from world y), the empty rack's nearest slot and the plate's offsets from that slot (mm: across, along x)."""
    p = np.asarray(st["pos"], float); R = _rotm(st["quat_wxyz"])
    n = R[:, 1]; tilt = math.degrees(math.acos(min(1.0, abs(float(n[1])))))
    lift = 1000.0 * (p[2] - spec["plate"]["center"][2])
    bottom = 1000.0 * (p[2] - PLATE_R * math.sqrt(max(0.0, 1 - n[2] ** 2)) - BT)
    de = spec["dest"]; d = [abs(p[1] - y) for y in de["slots_y"]]; k = int(np.argmin(d))
    return lift, bottom, tilt, k, 1000.0 * d[k], 1000.0 * (p[0] - de["center_xy"][0])


def extra_state(env):
    """30 Hz: plate_lift_mm, plate_bottom_mm, plate_tilt_deg, dest_slot, dest_off_mm (across the slot), dest_dx_mm (along
    it); the first time it has risen 1 mm, the event plate_freed."""
    st = getattr(env, "_pl", None)
    if st is None:
        st = env._pl = {"freed": False}
    lift, bottom, tilt, k, off, dx = plate_geom(env.spec, env.part_state("plate"))
    if not st["freed"] and lift > 1.0:
        st["freed"] = True
        env.event("plate_freed", lift_mm=round(lift, 2), label="declared: the plate came loose")
    return {"plate_lift_mm": round(lift, 2), "plate_bottom_mm": round(bottom, 2), "plate_tilt_deg": round(tilt, 3),
            "dest_slot": k, "dest_off_mm": round(off, 2), "dest_dx_mm": round(dx, 2), "plate_freed": bool(st["freed"])}


def hud(env):
    try:
        lift, bottom, tilt, k, off, dx = plate_geom(env.spec, env.part_state("plate"))
        return f"Measured: plate {lift:.0f} mm up, tilted {tilt:.1f} deg; nearest empty slot {off:.0f} mm off"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; pl = sp["plate"]
    s = env.part_state("plate")
    lift, bottom, tilt, k, off, dx = plate_geom(sp, s)
    objs = {"plate": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "r_m": PLATE_R,
                      "t_m": PLATE_T, "mass_kg": PLATE_MASS, "slot": pl["slot"], "lift_m": round(lift / 1000, 5),
                      "note": "pos = the plate's centre; its faces are normal to world y; how snugly it sits is not reported"}}
    fx = {"packed_rack": {"center_xy": sp["rack"]["center_xy"], "slots_y": sp["rack"]["slots_y"], "floor_z": sp["rack"]["floor_z"],
                          "tine_top_z": sp["rack"]["tine_top_z"], "length_x_m": RACK_X, "tines_x": [-TINE_X, TINE_X],
                          "note": "slots along y, 12 mm apart; ribs 20 mm tall and two tines 90 mm tall between slots; every slot "
                                  "but the blue-rimmed plate's holds a plate (static)"},
          "empty_rack": {"center_xy": sp["dest"]["center_xy"], "slots_y": sp["dest"]["slots_y"], "floor_z": sp["dest"]["floor_z"],
                         "pitch_m": DEST_PITCH, "note": "4 slots 20 mm apart along y: 17 mm between its ribs and tines"},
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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "racks_side": ((0.20, -0.02, BT + 0.25), (0.48, -0.02, BT + 0.10), 28.0),   # from the robot's side, along x
        "racks_top": ((0.46, -0.30, BT + 0.55), (0.46, -0.02, BT + 0.12), 30.0),
    }

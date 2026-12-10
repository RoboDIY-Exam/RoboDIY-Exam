"""Scene module of the RoboDIY Exam task toast-stuck-in-the-toaster (OmniGibson: a BEHAVIOR-1K house): a slice of toast is
stuck in the toaster; take it out and put it on the plate, lying flat.

Coordinates: metres, Z up, the house's frame (Wainscott_0_int; only its kitchen is loaded). The arm stands on a pedestal in
the aisle in front of the wall counter (top z 0.920), facing +y (the counter and the wall). On the counter: a two-slice
toaster (the task's own: 270 x 170 x 190 mm, 1.8 kg, stainless body, black top, two parallel slots 144 mm long) with one
BEHAVIOR-1K slice of toast (toast/ygginu, scaled per seed: 108-116 x 114-122 x 11-13 mm) standing in one slot, its top
edge 15-22 mm below the rim, the slot 5.0-5.8 mm wider than the slice on each side; and a BEHAVIOR-1K plate
(plate/ivuveo) to its -x side. Dynamic parts: the toast, the toaster, the plate. No declared mechanism (the toaster's
lever does not work).
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "toast-stuck-in-the-toaster"
TITLE = "Toast stuck in the toaster"
GOAL = "A slice of toast is stuck in the toaster. Take it out and put it on the plate, lying flat."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints)."
COUNTER_Z = 0.920                             # Wainscott_0_int countertop_tpuwys_1 top
TOAST_SRC = (0.13559, 0.15607, 0.008009)      # BEHAVIOR toast/ygginu bounding box at scale 1 (width, height standing, thickness)
SLOT_L, SLOT_YC, TOASTER_H = 0.144, 0.030, 0.190
BASE = [6.40, 11.83, 0.86]
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((6.95, 11.35, 1.55), (6.40, 12.30, 0.95), 24.0)
PIP_OFF = (0.18, -0.20, 0.14)
PIP_FOCAL = 36.0
PARTS = {"toaster": ROOT + "/Toaster"}        # + "toast", "plate" (BEHAVIOR; og_backend adds them)
SEALABLE = {"toaster": True, "toast": False, "plate": True}
DECLARED_JOINTS = []
IK_SMOOTH = True
GEOM = {}                                     # measured at build time (post_build): BEHAVIOR objects' bounds about their origin


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the toaster's place and turn, which slot holds the slice, the slot's width (the gap
    beside the slice: 5.0-5.8 mm a side) and depth (the slice's top 15-22 mm below the rim), the slice's size, thickness,
    mass and place along the slot, the plate's place."""
    rng = np.random.default_rng(600 + int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    t, h, w = U(0.0110, 0.0130), U(0.114, 0.122), U(0.108, 0.116)
    gap, below = U(0.0050, 0.0058), U(0.015, 0.022)
    slot = str(rng.choice(["front", "back"]))
    W, D = t + 2 * gap, h + below
    tx, ty, tyaw = U(6.58, 6.66), U(12.29, 12.31), U(-4.0, 4.0)
    px, py = U(6.08, 6.15), U(12.32, 12.35)
    dx, mass = U(-0.006, 0.006), U(0.024, 0.036)
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": COUNTER_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4)],   # facing +y
        "toaster": {"xy": [tx, ty], "yaw_deg": tyaw, "slot_W": W, "slot_D": D, "slot_L": SLOT_L, "slot": slot, "mass": 1.8, "mu": 0.5},
        "toast": {"w": w, "h": h, "t": t, "dx": dx, "mass": mass, "gap": gap, "below": below,
                  "scale": [w / TOAST_SRC[0], h / TOAST_SRC[1], t / TOAST_SRC[2]]},
        "plate": {"xy": [px, py]},
        "station": {"center_xy": [5.72, 11.75], "top_z": BASE[2] + 0.22, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": COUNTER_Z + TOASTER_H + 0.02,
        "hidden": [],
    }
    return spec


def workspace(spec):
    return {"x": [5.50, 6.95], "y": [11.55, 12.70], "z": [0.93, 1.60]}


def _toaster_T(spec):
    tw = spec["toaster"]; c, s = math.cos(math.radians(tw["yaw_deg"])), math.sin(math.radians(tw["yaw_deg"]))
    return tw["xy"][0], tw["xy"][1], c, s


def toast_start(spec):
    tw, ts = spec["toaster"], spec["toast"]
    tx, ty, c, s = _toaster_T(spec)
    ys = -SLOT_YC if tw["slot"] == "front" else SLOT_YC
    zc = TOASTER_H - tw["slot_D"]
    return [tx + c * ts["dx"] - s * ys, ty + s * ts["dx"] + c * ys, COUNTER_Z + zc + ts["h"] / 2 + 0.0008]


# ------------------------------------------------------------------------------------------------ OmniGibson
def OG_SCENE(spec):
    return {"scene_model": "Wainscott_0_int", "load_room_instances": ["kitchen_0"]}


def _qzx(rz, rx):
    cz, sz, cx, sx = math.cos(rz / 2), math.sin(rz / 2), math.cos(rx / 2), math.sin(rx / 2)
    return [cz * sx, sz * sx, sz * cx, cz * cx]                    # x, y, z, w of Rz(rz) * Rx(rx)


def OG_OBJECTS(spec):
    ts = spec["toast"]
    return [
        {"name": "toast", "category": "toast", "model": "ygginu", "scale": ts["scale"], "mass": ts["mass"],
         "position": toast_start(spec), "orientation": _qzx(math.radians(spec["toaster"]["yaw_deg"]), math.pi / 2), "part": True},
        {"name": "plate", "category": "plate", "model": "ivuveo", "position": [spec["plate"]["xy"][0], spec["plate"]["xy"][1], COUNTER_Z + 0.012],
         "part": True},
    ]


# ------------------------------------------------------------------------------------------------ build
def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.24, 0.24, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.24, 0.24, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    info["toaster"] = add_toaster(A, spec)
    return info


def add_toaster(A, spec):
    """Own two-slice toaster: every visible surface is also a collision box, except the thin slot liners (visual only).
    Local frame: origin at the bottom centre, x along the slots, the "front" slot at -y."""
    tw = spec["toaster"]; P = PARTS["toaster"]
    S.rigid(A, P, (tw["xy"][0], tw["xy"][1], COUNTER_Z + 0.0005), tw["yaw_deg"], tw["mass"])
    stain = A.mat("Stainless", (.80, .81, .82), .28, .92); black = A.mat("ToasterBlack", (.025, .025, .028), .35)
    inner = A.mat("SlotInner", (.10, .09, .085), .7, .3); wire = A.mat("Wire", (.55, .32, .18), .45, .6)
    pm = A.pmat("toaster", tw["mu"], tw["mu"])
    W, D, L = tw["slot_W"], tw["slot_D"], SLOT_L
    X, Y, Z = 0.135, 0.085, TOASTER_H; zc = Z - D; zt = Z - 0.007
    yf0, yf1, yb0, yb1 = -SLOT_YC - W / 2, -SLOT_YC + W / 2, SLOT_YC - W / 2, SLOT_YC + W / 2
    k = [0]

    def part(lo, hi, mat, collide=True):
        k[0] += 1; c = [(a + b) / 2 for a, b in zip(lo, hi)]; s = [b - a for a, b in zip(lo, hi)]
        A.box(P + f"/V{k[0]:02d}", c, s, mat, .0008)
        if collide:
            A.collider_box(P + f"/C{k[0]:02d}", c, s, pm, .0005)
    part([-0.128, -0.078, 0.0], [0.128, 0.078, 0.012], black)                      # plinth
    for (y0, y1) in [(-Y, yf0), (yb1, Y)]:                                         # front and back walls
        part([-X, y0, 0.012], [X, y1, zt], stain); part([-X, y0, zt], [X, y1, Z], black)
    for (x0, x1) in [(-X, -L / 2), (L / 2, X)]:                                    # end blocks
        part([x0, yf0, 0.012], [x1, yb1, zt], stain); part([x0, yf0, zt], [x1, yb1, Z], black)
    part([-L / 2, yf1, 0.012], [L / 2, yb0, zt], stain); part([-L / 2, yf1, zt], [L / 2, yb0, Z], black)   # middle wall
    for (y0, y1) in [(yf0, yf1), (yb0, yb1)]:                                      # carriages under the slots
        part([-L / 2, y0, 0.012], [L / 2, y1, zc], inner)
        e = 0.0003
        for yw, s in [(y0, 1), (y1, -1)]:                                          # visual liners and heating wires
            part([-L / 2 + 0.001, min(yw, yw + s * e), zc], [L / 2 - 0.001, max(yw, yw + s * e), zt - 0.002], inner, collide=False)
            for j in range(0, 9, 2):
                xx = -L / 2 + 0.012 + j * (L - 0.024) / 8
                part([xx - 0.0012, min(yw + s * e, yw + 2 * s * e), zc + 0.006], [xx + 0.0012, max(yw + s * e, yw + 2 * s * e), zt - 0.010], wire, collide=False)
    part([X, -0.013, Z - 0.075], [X + 0.024, 0.013, Z - 0.060], black)            # the lever (stuck down)
    return {"path": P}


def post_build(H, spec):
    """Bounds of the BEHAVIOR objects about their origin, measured on the authored stage (before play)."""
    from pxr import Usd, UsdGeom
    stage = H["stage"]
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    for name in ("plate", "toast"):
        try:
            obj = H["og_objects"][name]
            r = cache.ComputeWorldBound(stage.GetPrimAtPath(obj.prim_path)).ComputeAlignedRange()
            lo, hi = np.array(r.GetMin(), float), np.array(r.GetMax(), float)
            GEOM[name] = {"lo": lo.tolist(), "hi": hi.tolist()}
        except Exception as e:                                       # noqa: BLE001
            GEOM[name] = {"error": str(e)}
    p0 = [spec["plate"]["xy"][0], spec["plate"]["xy"][1], COUNTER_Z + 0.012]
    g = GEOM.get("plate", {})
    if "lo" in g:
        GEOM["plate_d"] = round(float(max(g["hi"][0] - g["lo"][0], g["hi"][1] - g["lo"][1])), 4)
        GEOM["plate_rim_above_origin"] = round(float(g["hi"][2] - p0[2]), 4)
        GEOM["plate_bottom_below_origin"] = round(float(p0[2] - g["lo"][2]), 4)
    g = GEOM.get("toast", {})
    if "lo" in g:                                                    # the slice's centre about its origin, in its own frame
        q = _qzx(math.radians(spec["toaster"]["yaw_deg"]), math.pi / 2)
        R0 = _quat_mat([q[3], q[0], q[1], q[2]])
        c = (np.array(g["lo"]) + np.array(g["hi"])) / 2 - np.array(toast_start(spec))
        GEOM["toast_centre_local"] = np.round(R0.T @ c, 5).tolist()
    return dict(GEOM)


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def _quat_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def toast_centre(pos, quat):
    return np.asarray(pos, float) + _quat_mat(quat) @ np.array(GEOM.get("toast_centre_local", [0.0, 0.0, 0.0]))


def toast_aabb(pos, quat, ts):
    """The slice as a box (local x = width, y = height when standing, z = thickness) about its centre."""
    R = _quat_mat(quat); h = np.abs(R) @ (np.array([ts["w"], ts["h"], ts["t"]]) / 2); p = toast_centre(pos, quat)
    return [np.round(p - h, 4).tolist(), np.round(p + h, 4).tolist()]


def privileged_observation(env):
    sp = env.spec; tw = sp["toaster"]; ts = sp["toast"]
    toast, toaster, plate = env.part_state("toast"), env.part_state("toaster"), env.part_state("plate")
    R = _quat_mat(toaster["quat_wxyz"]); o = np.asarray(toaster["pos"], float)
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    slots = [{"name": nm, "centre_xy": np.round((o + R @ np.array([0.0, ys, TOASTER_H]))[:2], 4).tolist(), "length_m": SLOT_L,
              "width_m": round(tw["slot_W"], 4)} for nm, ys in (("front", -SLOT_YC), ("back", SLOT_YC))]
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    pd = GEOM.get("plate_d", 0.27); rim = GEOM.get("plate_rim_above_origin", 0.02)
    return {"objects": {
                "toast": {"pos": rnd(toast_centre(toast["pos"], toast["quat_wxyz"])), "quat_wxyz": rnd(toast["quat_wxyz"]),
                          "aabb": toast_aabb(toast["pos"], toast["quat_wxyz"], ts),
                          "note": "pos = the slice's centre; its large faces are normal to its local z"},
                "toaster": {"pos": rnd(toaster["pos"]), "quat_wxyz": rnd(toaster["quat_wxyz"]), "note": "pos = the centre of its bottom"},
                "plate": {"pos": rnd(plate["pos"]), "quat_wxyz": rnd(plate["quat_wxyz"])}},
            "fixtures": {"counter_top_z": COUNTER_Z,
                         "toaster": {"top_z": round(float((o + R @ np.array([0, 0, TOASTER_H]))[2]), 4), "body_size_m": [0.270, 0.170, 0.190],
                                     "slot_axis_yaw_deg": round(yaw, 2), "slots": slots},
                         "plate": {"centre_xy": rnd(plate["pos"][:2]), "diameter_m": pd, "rim_top_z": round(plate["pos"][2] + rim, 4)},
                         "toast_size_m": {"width": round(ts["w"], 4), "height": round(ts["h"], 4), "thickness": round(ts["t"], 4)},
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "+y",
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
    return {
        "overview": MAIN_CAM,
        "counter": ((6.40, 11.85, 1.45), (6.40, 12.30, 0.95), 28.0),
        "toaster_side": ((6.95, 12.05, 1.25), (6.62, 12.30, 1.05), 34.0),
    }

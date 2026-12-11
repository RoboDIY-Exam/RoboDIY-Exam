"""Scene module of the RoboDIY Exam task pizza-onto-the-board (OmniGibson: a BEHAVIOR-1K house): move the pizza from
the rimmed baking sheet onto the round pizza board.

Coordinates: metres, Z up, the house's frame (Beechwood_0_int; only its kitchen is loaded). The arm stands on a cart east
of the kitchen island, facing west (-x) over the island top (z 0.87). On the island: a rimmed baking sheet (380 x 420 mm)
holding a BEHAVIOR pepperoni pizza (264-302 mm, 0.75 kg), and the round wooden pizza board (380 mm) north of it. Hidden:
the baking sheet's friction against the pizza. Dynamic parts: the pizza (BEHAVIOR), the sheet, the board. No declared
mechanism. (The short version of pizza-service-clear-plate-cover: no warming dome.)
"""
import math

import numpy as np

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials

TASK_ID = "pizza-onto-the-board"
TITLE = "Pizza onto the board"
GOAL = "Move the pizza from the baking sheet onto the pizza board."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = "BEHAVIOR-1K kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · sheet friction hidden"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The baking sheet's grip on the pizza is not reported."
ISLAND_Z = 0.8698                             # the kitchen island's top (measured: its countertop collider)
CART_Z = 0.780                                # the arm's base, on its cart
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -7.10, 1.75), (-0.05, -7.55, 0.90), 24.0)
PIP_OFF = (0.20, 0.22, 0.14)
PIP_FOCAL = 34.0
PARTS = {"tray": ROOT + "/Tray", "board": ROOT + "/Board"}     # + "pizza" (BEHAVIOR; og_backend adds it)
SEALABLE = {"tray": False, "board": False, "pizza": False}
DECLARED_JOINTS = []
IK_SMOOTH = True
PIZZA_R_AT_SCALE_1 = 0.2358                   # the BEHAVIOR pizza vyfhkm: radius at scale 1 (measured)
PIZZA_H_AT_SCALE_1 = 0.0300                   # its thickness at scale 1 (measured)
PIZZA_ORIGIN_AT_SCALE_1 = 0.0075              # its origin above its underside at scale 1 (measured: 4.5 mm at scale 0.60)
PAN = {"lx": 0.38, "ly": 0.42, "rim_h": 0.016, "floor_t": 0.002, "wall_t": 0.002, "flare": 0.004, "mass": 0.6}
BOARD = {"d": 0.380, "t": 0.025, "mass": 1.6, "mu": 0.5}


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: where the sheet sits and where the pizza lies on it (and the pizza's size and turn),
    the board's place; hidden: the sheet's friction against the pizza. (The draws of pizza-service-clear-plate-cover, its
    dome left out.)"""
    rng = np.random.default_rng(3400 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    pan = [-0.17 + j(0.02), -7.64 + j(0.015)]
    scale = 0.60 + j(0.04)
    r = PIZZA_R_AT_SCALE_1 * scale
    slack_x = max(0.0, PAN["lx"] / 2 - PAN["wall_t"] - r - 0.008)
    slack_y = max(0.0, PAN["ly"] / 2 - PAN["wall_t"] - r - 0.008)
    pizza_xy = [pan[0] + j(min(0.02, slack_x)), pan[1] + j(min(0.02, slack_y))]
    pan_mu = float(rng.choice([0.15, 0.30, 0.55, 0.80]))
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": ISLAND_Z,
        "robot_base": [0.40, -7.42, CART_Z], "robot_base_quat_wxyz": [0.0, 0.0, 0.0, 1.0],     # facing -x (west)
        "pan": {"center_xy": pan, **PAN, "mu": pan_mu},
        "pizza": {"xy": pizza_xy, "scale": scale, "radius": r, "height": PIZZA_H_AT_SCALE_1 * scale, "yaw_deg": float(rng.uniform(-180, 180)),
                  "mass": 0.75, "origin_above_underside": PIZZA_ORIGIN_AT_SCALE_1 * scale},
        "board": {"center_xy": [-0.17 + j(0.01), -7.205 + j(0.006)], **BOARD},
        "station": {"center_xy": [0.40, -6.82], "top_z": CART_Z + 0.30, "opening": [0.40, 0.22], "depth": 0.34},   # wide: the tongs span 320 mm
        "clear_top_z": ISLAND_Z + 0.06,
        "limits": {"board_xy_mm": 40.0},
        "hidden": ["pan.mu"],
    }
    spec["derived"] = {"pan_floor_top_z": ISLAND_Z + PAN["floor_t"], "board_top_z": ISLAND_Z + BOARD["t"]}
    return spec


def workspace(spec):
    return {"x": [-0.60, 0.75], "y": [-8.30, -6.55], "z": [0.78, 1.50]}


# ------------------------------------------------------------------------------------------------ OmniGibson
def OG_SCENE(spec):
    return {"scene_model": "Beechwood_0_int", "load_room_instances": ["kitchen_0"]}


def OG_OBJECTS(spec):
    p = spec["pizza"]; y = math.radians(p["yaw_deg"])
    return [{"name": "pizza", "category": "pizza", "model": "vyfhkm", "scale": [p["scale"]] * 3, "mass": p["mass"],
             "position": [p["xy"][0], p["xy"][1], spec["derived"]["pan_floor_top_z"] + p["origin_above_underside"] + 0.0008],
             "orientation": [0.0, 0.0, math.sin(y / 2), math.cos(y / 2)], "part": True}]


# ------------------------------------------------------------------------------------------------ geometry helpers
def _cyl(r, z0, z1, n=24, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase), z] for k in range(n) for z in (z0, z1)]


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    cart = A.mat("CartGrey", (.42, .44, .46), .45, .4)
    A.box(ROOT + "/Cart/Top", (bx, by, bz - 0.015), (0.50, 0.50, 0.03), cart, .003)
    A.box(ROOT + "/Cart/Body", (bx, by, (bz - 0.03) / 2), (0.44, 0.44, bz - 0.03), A.mat("CartBody", (.30, .31, .33), .5, .3), .004)
    A.collider_box(ROOT + "/Cart/Col", (bx, by, bz / 2), (0.50, 0.50, bz), A.pmat("cart", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    info["tray"] = add_tray(A, spec)
    info["board"] = add_board(A, spec)
    return info


def add_tray(A, spec):
    """The rimmed baking sheet: floor + 4 flared walls + rolled lips (one rigid body). Its friction is hidden."""
    p = spec["pan"]; cx, cy = p["center_xy"]; P = PARTS["tray"]
    S.rigid(A, P, (cx, cy, ISLAND_Z + 0.0005), 0.0, p["mass"])
    lk = A.mat("SheetPan", (.16, .16, .17), .42, .85)
    pm = A.pmat(f"pan_{int(round(p['mu'] * 100))}", p["mu"], p["mu"], "average")
    hx, hy, tf, tw, fl, zt = p["lx"] / 2, p["ly"] / 2, p["floor_t"], p["wall_t"], p["flare"], p["floor_t"] + p["rim_h"]
    parts = [_box([-hx, -hy, 0.0], [hx, hy, tf])]
    for sx in (-1, 1):
        parts.append([[sx * (hx - tw), -hy, 0], [sx * hx, -hy, 0], [sx * (hx - tw + fl), -hy, zt], [sx * (hx + fl), -hy, zt],
                      [sx * (hx - tw), hy, 0], [sx * hx, hy, 0], [sx * (hx - tw + fl), hy, zt], [sx * (hx + fl), hy, zt]])
        a, b = sorted((sx * (hx + fl - 0.005), sx * (hx + fl + 0.001)))
        parts.append(_box([a, -hy - fl, zt - 0.004], [b, hy + fl, zt + 0.0015]))
    for sy in (-1, 1):
        parts.append([[-hx, sy * (hy - tw), 0], [-hx, sy * hy, 0], [-hx, sy * (hy - tw + fl), zt], [-hx, sy * (hy + fl), zt],
                      [hx, sy * (hy - tw), 0], [hx, sy * hy, 0], [hx, sy * (hy - tw + fl), zt], [hx, sy * (hy + fl), zt]])
        a, b = sorted((sy * (hy + fl - 0.005), sy * (hy + fl + 0.001)))
        parts.append(_box([-hx - fl, a, zt - 0.004], [hx + fl, b, zt + 0.0015]))
    for k, pts in enumerate(parts):
        A.make_collider(A.hull(P + f"/P{k}", pts, lk), pm, .0005)
    return {"path": P}


def add_board(A, spec):
    b = spec["board"]; cx, cy = b["center_xy"]; P = PARTS["board"]
    S.rigid(A, P, (cx, cy, ISLAND_Z + 0.0005), 0.0, b["mass"])
    h = A.hull(P + "/Wood", _cyl(b["d"] / 2, 0.0, b["t"], n=32), A.mat("BoardWood", (.72, .52, .30), .6))
    A.make_collider(h, A.pmat("board", b["mu"], b["mu"]), .0005)
    return {"path": P}


def add_lights(A, spec):
    return None                                       # the house is lit


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Cart" in p: return "cart"
    if "/World/scene_" in p:                          # the house: floors, walls, the island's countertop, cabinets
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def hud(env):
    try:
        p = env.part_state("pizza")["pos"]; b = env.part_state("board")["pos"]
        return f"Measured: pizza {1000 * math.hypot(p[0] - b[0], p[1] - b[1]):.0f} mm from the board's centre"
    except Exception:
        return ""


def _aabb(c, r, z0, z1):
    return [[round(c[0] - r, 4), round(c[1] - r, 4), round(z0, 4)], [round(c[0] + r, 4), round(c[1] + r, 4), round(z1, 4)]]


def privileged_observation(env):
    sp = env.spec; pz = env.part_state("pizza"); tr = env.part_state("tray"); bd = env.part_state("board")
    r = sp["pizza"]["radius"]; pa = sp["pan"]
    rnd = lambda v, n=5: np.round(np.asarray(v, float), n).tolist()
    return {"objects": {
                "pizza": {"pos": rnd(pz["pos"]), "quat_wxyz": rnd(pz["quat_wxyz"]), "diameter_m": round(2 * r, 4),
                          "thickness_m": round(sp["pizza"]["height"], 4), "mass_kg": sp["pizza"]["mass"],
                          "aabb": _aabb(pz["pos"], r, pz["pos"][2] - sp["pizza"]["origin_above_underside"], pz["pos"][2] - sp["pizza"]["origin_above_underside"] + sp["pizza"]["height"]),
                          "underside_below_pos_m": round(sp["pizza"]["origin_above_underside"], 4),
                          "note": "rigid (BEHAVIOR-1K pepperoni pizza); its underside is underside_below_pos_m below pos"},
                "tray": {"pos": rnd(tr["pos"]), "quat_wxyz": rnd(tr["quat_wxyz"]),
                         "aabb": [[round(tr["pos"][0] - pa["lx"] / 2 - pa["flare"], 4), round(tr["pos"][1] - pa["ly"] / 2 - pa["flare"], 4), round(tr["pos"][2], 4)],
                                  [round(tr["pos"][0] + pa["lx"] / 2 + pa["flare"], 4), round(tr["pos"][1] + pa["ly"] / 2 + pa["flare"], 4), round(tr["pos"][2] + pa["floor_t"] + pa["rim_h"], 4)]],
                         "note": "rimmed baking sheet; pos = centre of its floor's underside; its grip on the pizza is not reported"},
                "board": {"pos": rnd(bd["pos"]), "quat_wxyz": rnd(bd["quat_wxyz"]), "diameter_m": sp["board"]["d"], "thickness_m": sp["board"]["t"]}},
            "fixtures": {"tray_floor_top_z": round(sp["derived"]["pan_floor_top_z"], 5),
                         "board_centre_xy": rnd(bd["pos"][:2]), "board_top_z": round(bd["pos"][2] + sp["board"]["t"], 5),
                         "island_top_z": ISLAND_Z, "robot_base_xyz": sp["robot_base"], "robot_faces": "-x (west)",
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
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "island": ((0.35, -7.42, 1.55), (-0.17, -7.42, 0.88), 30.0),
    }

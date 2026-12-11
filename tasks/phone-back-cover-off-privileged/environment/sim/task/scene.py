"""Scene module of the RoboDIY Exam task phone-back-cover-off.

Pry the snap-on back cover off the phone and put it in the parts tray.

An electronics service cell in a warehouse bay (the ESD bench of the chip, reset and memory-module tasks). On the bench
an orange silicone repair pad holds a phone face down in a pocket (the phone does not move). Its back cover (146 x 71 mm,
2.5 mm thick, a slippery glass back with a raised camera island) sits recessed in the phone's side wall (2 mm thick,
0.5 mm seam, its top flush with the cover's), on a rim (3 mm wide, 4 mm tall) that a skirt under the cover fits inside.
The cover's edge overhangs the rim by 3 mm over a slot 4 mm tall; the slot is reached only through five pry windows (16
mm wide, 4.6 mm tall) in each long side of the wall. The cover is held down by snap clips on the rim along both long
sides, in pairs across the phone; how many pairs, where along the phone and how strong they are is hidden. A grey parts
tray stands on the bench.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
can touch is a real PhysX collider (pad, frame: base, side wall and rim; cover: plate, skirt, camera island; tray); the bay around the cell is visual only. The
pad, the phone's frame and the tray are static; the cover is a free rigid body.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Clips/): each snap clip is a breakable D6 joint world -> cover at a point
on the rim's top, which resists only pull-off (its transZ upper limit 0; the other axes free: the skirt in the rim locates
the cover sideways, the rim carries it downward); PhysX breaks a clip when its constraint force exceeds its break force
(15-22 N). A pry near a clip breaks it; the clips further away hold, and the cover hinges about them.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "phone-back-cover-off"
TITLE = "Pry the back cover off the phone"
GOAL = "Pry the snap-on back cover off the phone and put it in the parts tray."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 47000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · snap clips = declared breakable joints (pairs, places and strength hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: where the cover's snap clips are and how strong."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.25, -0.80, 1.28), (0.44, -0.05, 0.80), 30.0)
PIP_OFF = (0.10, -0.14, 0.09)
PIP_FOCAL = 50.0
PARTS = {"cover": ROOT + "/Cover/base_link"}
SEALABLE = {"cover": True}
DECLARED_JOINTS = [ROOT + "/Clips/"]
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

PAD = (0.200, 0.110, 0.003)                   # silicone repair pad: x, y, thickness
HL, HW, RC = 0.073, 0.0355, 0.009             # the cover: half length, half width, corner radius
COVER_T = 0.0025
ISLAND = (0.045, 0.026, 0.0060)          # the camera island on the cover's top: centre along the phone, side, height
BEAD_H = 0.0050                               # the frame's base (the slot's floor) above the pad
FRAME_GAP, FRAME_W = 0.0005, 0.0020           # the frame's side wall round the cover: the seam, the wall
WIN_U, WIN_W, WIN_SILL, WIN_TOP = (-0.050, -0.025, 0.0, 0.025, 0.050), 0.016, 0.0002, 0.0008   # pry windows in the side wall
RIM_IN, RIM_W, RIM_H = 0.0030, 0.0030, 0.0040 # the rim: inset from the cover's edge, wall, height (= the slot's height)
SKIRT_GAP, SKIRT_W, SKIRT_H = 0.0004, 0.0015, 0.0030
COVER_MASS, COVER_MU = 0.030, 0.12
CLIP_Y = HW - RIM_IN - RIM_W / 2              # the clips sit on the rim's top, along its middle
TRAY_IN, TRAY_WALL, TRAY_H, TRAY_FLOOR = (0.165, 0.095), 0.004, 0.015, 0.003


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    px, py, pyaw = 0.47 + j(0.020), 0.06 + j(0.030), j(8.0)
    tx, ty, tyaw = 0.36 + j(0.020), -0.24 + j(0.020), j(8.0)
    m = int(rng.integers(3, 5))               # hidden: 3 or 4 pairs of clips
    span = 0.110
    us = [round(-span / 2 + span * k / (m - 1) + j(0.010), 4) for k in range(m)]
    clips = [{"u": u, "side": s, "break_N": round(float(rng.uniform(15.0, 22.0)), 2)} for u in us for s in (-1, 1)]
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    ptop = BT + PAD[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": ptop + BEAD_H + RIM_H + COVER_T + 0.06,
        "phone": {"center_xy": r5([px, py]), "yaw_deg": round(pyaw, 3), "pad_top_z": round(ptop, 5),
                  "slot_floor_z": round(ptop + BEAD_H, 5), "cover_seat_z": round(ptop + BEAD_H + RIM_H, 5),
                  "cover_top_z": round(ptop + BEAD_H + RIM_H + COVER_T, 5), "island_top_z": round(ptop + BEAD_H + RIM_H + COVER_T + ISLAND[2], 5)},
        "clips": clips,
        "tray": {"center_xy": r5([tx, ty]), "yaw_deg": round(tyaw, 3), "inner": list(TRAY_IN), "floor_z": round(BT + TRAY_FLOOR, 5),
                 "rim_z": round(BT + TRAY_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["clips (how many pairs, where along the phone, how strong each)"],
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
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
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
    # parts rack with small enclosures and boxed spare phones (visual)
    rack = A.mat("RackBlue", (.10, .24, .46), .45, .3); grey = A.mat("BoxGrey", (.62, .64, .61), .5)
    rx, ry = 1.30, 0.95
    A.box(P + "/Rack/Frame", (rx, ry, 0.70), (0.50, 1.10, 1.40), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (rx - 0.01, ry, 0.30 + 0.42 * k), (0.48, 1.06, 0.02), grey, .002)
        for m in range(3):
            A.box(P + f"/Rack/Box{k}_{m}", (rx - 0.02, ry - 0.34 + 0.34 * m, 0.40 + 0.42 * k), (0.30, 0.22, 0.17), grey, .003)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Aluminium-profile ESD workbench (1.26 x 1.24 m) with a grey-green ESD mat; the robot on a riser plate; a back upright
    with an LED bar and a work-instruction monitor."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9)
    mat_esd = A.mat("ESDMat", (.085, .13, .125), .9)
    mdf = A.mat("WorktopEdge", (.16, .16, .17), .6)
    dark = A.mat("DarkPlastic", (.03, .03, .035), .55)
    x0, x1, y0, y1 = -0.34, 0.92, -0.52, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Worktop", (cx, cy, BT - 0.017), (W, D, 0.03), mdf, .003)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), mat_esd, .0008, .5)
    A.collider_box(P + "/WorktopCollider", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2 + 0.03), (0.045, 0.045, BT - 0.062), alu, .004)
            A.prism(nm("Foot_", x, y), (x, y, 0.015), 0.03, 0.03, dark, 20)
    for y in [y0 + .03, y1 - .03]:
        A.box(nm("RailX_", y), (cx, y, 0.18), (W - 0.06, 0.045, 0.045), alu, .004)
        A.box(nm("TopRailX_", y), (cx, y, BT - 0.055), (W - 0.06, 0.045, 0.045), alu, .004)
    for x in [x0 + .03, x1 - .03]:
        A.box(nm("RailY_", x), (x, cy, 0.18), (0.045, D - 0.06, 0.045), alu, .004)
    A.box(P + "/LowerShelf", (cx, cy, 0.215), (W - 0.1, D - 0.1, 0.018), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    for y in [y0 + .06, y1 - .06]:
        A.box(nm("Upright_", y), (x0 + 0.02, y, BT + 0.62), (0.045, 0.045, 1.24), alu, .004)
    A.box(P + "/UprightTop", (x0 + 0.02, cy, BT + 1.24), (0.045, D - 0.08, 0.045), alu, .004)
    A.box(P + "/LEDBar", (x0 + 0.05, cy, BT + 1.20), (0.06, D - 0.2, 0.03), A.mat("LEDHousing", (.75, .76, .77), .4, .5), .003)
    A.box(P + "/LEDDiffuser", (x0 + 0.05, cy, BT + 1.184), (0.045, D - 0.22, 0.004), A.mat("LEDDiffuser", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.2)), .001)
    # work-instruction monitor (visual): dark screen with three step rows
    M = ROOT + "/Monitor"; mx, my, mz = -0.30, 0.50, BT + 0.62
    A.box(M + "/Arm", (mx, my, mz - 0.18), (0.03, 0.03, 0.36), alu, .003)
    A.box(M + "/Housing", (mx + 0.03, my, mz), (0.03, 0.54, 0.32), A.mat("MonitorBlack", (.02, .02, .022), .45), .006)
    A.box(M + "/Screen", (mx + 0.0455, my, mz), (0.001, 0.51, 0.29), A.mat("ScreenBg", (.03, .05, .08), .3, 0, emissive=(.05, .09, .16)), .0002)
    for k, col in enumerate([(.3, 2.2, .5), (.3, 1.0, 2.4), (2.4, 1.9, .5)]):
        A.box(M + f"/Row{k}", (mx + 0.0465, my + 0.06, mz + 0.09 - 0.09 * k), (0.001, 0.30, 0.035), A.mat(f"ScreenRow{k}", (.1, .1, .1), .3, 0, emissive=(col[0] * .4, col[1] * .4, col[2] * .4)), .0002)
        A.box(M + f"/Dot{k}", (mx + 0.0465, my - 0.17, mz + 0.09 - 0.09 * k), (0.001, 0.05, 0.05), A.mat(f"ScreenDot{k}", (.1, .1, .1), .3, 0, emissive=col), .0002)
    return {"worktop_z": BT, "bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- geometry helpers
def rr_pts(hx, hy, rc, z0, z1, n=6):
    """Points of a rounded-rectangle prism (half sizes hx, hy, corner radius rc) from z0 to z1."""
    pts = []
    for sx, sy, a0 in ((1, 1, 0.0), (-1, 1, 90.0), (-1, -1, 180.0), (1, -1, 270.0)):
        cx, cy = sx * (hx - rc), sy * (hy - rc)
        for i in range(n + 1):
            a = math.radians(a0 + 90.0 * i / n)
            for z in (z0, z1):
                pts.append([cx + rc * math.cos(a), cy + rc * math.sin(a), z])
    return np.array(pts)


def sector_pts(cx, cy, r_in, r_out, a0, a1, z0, z1, n=3):
    """Points whose convex hull approximates an annular sector about (cx, cy) (its inner chord tangent to r_in)."""
    pts = []; r_in_c = r_in / math.cos((a1 - a0) / 2)
    for t in (a0, a1):
        for z in (z0, z1):
            pts.append([cx + r_in_c * math.cos(t), cy + r_in_c * math.sin(t), z])
    for i in range(n + 1):
        t = a0 + (a1 - a0) * i / n
        for z in (z0, z1):
            pts.append([cx + r_out * math.cos(t), cy + r_out * math.sin(t), z])
    return np.array(pts)


def box_pts(lo, hi):
    return np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


def ring_pieces(hx, hy, rc, wall, z0, z1):
    """Convex pieces of a rounded-rectangle ring (outer half sizes hx, hy, outer corner radius rc > wall): four straight
    walls and two 45-degree sectors at each corner."""
    out = [box_pts([-(hx - rc), hy - wall, z0], [hx - rc, hy, z1]), box_pts([-(hx - rc), -hy, z0], [hx - rc, -hy + wall, z1]),
           box_pts([hx - wall, -(hy - rc), z0], [hx, hy - rc, z1]), box_pts([-hx, -(hy - rc), z0], [-hx + wall, hy - rc, z1])]
    for sx, sy, a0 in ((1, 1, 0.0), (-1, 1, 90.0), (-1, -1, 180.0), (1, -1, 270.0)):
        cx, cy = sx * (hx - rc), sy * (hy - rc)
        for k in range(2):
            a = math.radians(a0 + 45.0 * k); b = math.radians(a0 + 45.0 * (k + 1))
            out.append(sector_pts(cx, cy, rc - wall, rc, a, b, z0, z1))
    return out


def frame_wall_pieces(z0, zs, z1):
    """Convex pieces of the phone's side wall round the cover (from the base's top z0 to the cover's top z1), with the
    pry windows in both long sides: openings WIN_W wide from WIN_SILL above the base to WIN_TOP above the seat zs."""
    g = FRAME_GAP + FRAME_W; hx, hy, rc, w = HL + g, HW + g, RC + g, FRAME_W
    pieces = ring_pieces(hx, hy, rc, w, z0, z1)[2:]                     # the short walls and the corners
    xa = hx - rc
    cuts = [(u - WIN_W / 2, u + WIN_W / 2) for u in WIN_U]
    for ylo, yhi in ((hy - w, hy), (-hy, -hy + w)):
        x = -xa
        for c0, c1 in cuts:
            pieces.append(box_pts([x, ylo, z0], [c0, yhi, z1]))
            pieces.append(box_pts([c0, ylo, z0], [c1, yhi, z0 + WIN_SILL]))
            pieces.append(box_pts([c0, ylo, zs + WIN_TOP], [c1, yhi, z1]))
            x = c1
        pieces.append(box_pts([x, ylo, z0], [xa, yhi, z1]))
    return pieces


def _hull(A, path, pts, look=None, pmat=None, offset=0.0012, visual=True):
    """A convex hull: a collider (invisible) when pmat is given, else a visual."""
    if pmat is not None:
        prim = A.hull(path, np.asarray(pts, float), None)
        A.make_collider(prim, pmat, offset)
        UsdGeom.Imageable(prim).CreatePurposeAttr("guide")
        return prim
    return A.hull(path, np.asarray(pts, float), look)


# --------------------------------------------------------------------------------------------------- the task parts
def _w(spec, lx, ly, z):
    """A point in the phone's frame (x along its length) in the world."""
    p = spec["phone"]; ox, oy = _rot(p["yaw_deg"], lx, ly)
    return np.array([p["center_xy"][0] + ox, p["center_xy"][1] + oy, z])


def add_task(A, spec):
    p = spec["phone"]; px, py = p["center_xy"]; yaw = p["yaw_deg"]
    orange = A.mat("RepairPadOrange", (.92, .36, .06), .85)
    frame_look = A.mat("PhoneFrame", (.18, .19, .21), .35, .85)
    inner_look = A.mat("PhoneInside", (.05, .05, .06), .6)
    batt_look = A.mat("Battery", (.10, .12, .16), .5, .2)
    label_look = A.mat("BatteryLabel", (.80, .80, .78), .7)
    glass = A.mat("CoverGlass", (.06, .20, .22), .12, .2)
    cam_black = A.mat("CameraBlack", (.015, .015, .02), .2, .3)
    lens = A.mat("Lens", (.03, .04, .08), .05, .6)
    flash = A.mat("Flash", (.95, .90, .70), .3)
    pm_pad = A.pmat("silicone_pad", .9, .8)
    pm_frame = A.pmat("phone_frame", .3, .25)
    pm_cover = A.pmat("cover_glass", COVER_MU, COVER_MU, "min")
    # ---- the repair pad (static) with a pocket rim (visual stops) and the phone's frame (static, held face down in it)
    PP = ROOT + "/Phone"
    A.xform(PP, (px, py, BT), yaw)
    A.box(PP + "/Pad", (0, 0, PAD[2] / 2), PAD, orange, .002)
    A.collider_box(PP + "/ColPad", (0, 0, PAD[2] / 2), PAD, pm_pad, .001)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.box(PP + f"/Stop{sx + 1}{sy + 1}", (sx * (HL + 0.0055), sy * (HW - 0.012), PAD[2] + 0.002), (0.004, 0.016, 0.004), orange, .001)
    z0 = PAD[2]; zb = z0 + BEAD_H; zr = zb + RIM_H; g = FRAME_GAP + FRAME_W
    bead = rr_pts(HL + g, HW + g, RC + g, z0, zb, 6)
    _hull(A, PP + "/Base", bead, frame_look)
    _hull(A, PP + "/ColBase", bead, pmat=pm_frame)
    for k, pts in enumerate(ring_pieces(HL - RIM_IN, HW - RIM_IN, RC - RIM_IN, RIM_W, zb, zr)):
        _hull(A, PP + f"/Rim{k}", pts, inner_look)
        _hull(A, PP + f"/ColRim{k}", pts, pmat=pm_frame)
    for k, pts in enumerate(frame_wall_pieces(zb, zr, zr + COVER_T)):
        _hull(A, PP + f"/Wall{k}", pts, frame_look)
        _hull(A, PP + f"/ColWall{k}", pts, pmat=pm_frame)
    A.box(PP + "/Inside", (0, 0, zb + 0.0002), (2 * (HL - RIM_IN - RIM_W), 2 * (HW - RIM_IN - RIM_W), 0.0004), inner_look, .0001)
    A.box(PP + "/Battery", (-0.006, 0, zb + 0.0009), (0.090, 0.048, 0.0014), batt_look, .0006)
    A.box(PP + "/BatteryLabel", (-0.010, 0, zb + 0.00165), (0.050, 0.030, 0.0002), label_look, .0001)
    A.box(PP + "/FlexCable", (0.050, 0.012, zb + 0.0005), (0.030, 0.008, 0.0006), A.mat("FlexAmber", (.75, .45, .08), .5), .0002)
    # ---- the back cover: a free rigid body (plate + skirt), seated on the rim
    PC = ROOT + "/Cover"; PL = PARTS["cover"]
    A.xform(PC, (0, 0, 0), 0.0)
    S._rigid(A, PL, (float(px), float(py), float(p["cover_seat_z"])), yaw, COVER_MASS)
    plate = rr_pts(HL, HW, RC, 0.0, COVER_T, 6)
    _hull(A, PL + "/Plate", plate, glass)
    _hull(A, PL + "/ColPlate", plate, pmat=pm_cover, offset=0.001)
    sk = HL - RIM_IN - RIM_W - SKIRT_GAP, HW - RIM_IN - RIM_W - SKIRT_GAP, RC - RIM_IN - RIM_W - SKIRT_GAP
    for k, pts in enumerate(ring_pieces(sk[0], sk[1], max(sk[2], SKIRT_W + 0.0006), SKIRT_W, -SKIRT_H, 0.0)):
        _hull(A, PL + f"/Skirt{k}", pts, glass)
        _hull(A, PL + f"/ColSkirt{k}", pts, pmat=pm_cover, offset=0.001)
    # the camera island (a raised block on the glass: a collider) with three lenses and a flash (visual)
    ix, iw, ih = ISLAND
    isl = rr_pts(iw / 2, iw / 2, 0.005, COVER_T, COVER_T + ih, 4) + np.array([ix, 0.0, 0.0])
    _hull(A, PL + "/CameraIsland", isl, cam_black)
    _hull(A, PL + "/ColCameraIsland", isl, pmat=pm_cover, offset=0.001)
    ct = COVER_T + ih
    for k, (dx, dy) in enumerate(((-0.0055, -0.0055), (0.0055, -0.0055), (-0.0055, 0.0055))):
        A.prism(PL + f"/Lens{k}", (ix + dx, dy, ct + 0.0002), 0.0042, 0.0004, lens, 20)
    A.prism(PL + "/Flash", (ix + 0.0055, 0.0055, ct + 0.0001), 0.0016, 0.0002, flash, 12)
    # ---- the parts tray (static): floor and four walls
    t = spec["tray"]; T = ROOT + "/Tray"; IX, IY = TRAY_IN; Wt = TRAY_WALL
    tgrey = A.mat("TrayGrey", (.30, .32, .34), .7); pmt = A.pmat("tray_abs", .6, .5)
    A.xform(T, (t["center_xy"][0], t["center_xy"][1], BT), t["yaw_deg"])
    for nm_, c, sz in (("Floor", (0, 0, TRAY_FLOOR / 2), (IX + 2 * Wt, IY + 2 * Wt, TRAY_FLOOR)),
                       ("WallXm", (-(IX + Wt) / 2, 0, TRAY_H / 2), (Wt, IY + 2 * Wt, TRAY_H)),
                       ("WallXp", ((IX + Wt) / 2, 0, TRAY_H / 2), (Wt, IY + 2 * Wt, TRAY_H)),
                       ("WallYm", (0, -(IY + Wt) / 2, TRAY_H / 2), (IX, Wt, TRAY_H)),
                       ("WallYp", (0, (IY + Wt) / 2, TRAY_H / 2), (IX, Wt, TRAY_H))):
        A.box(T + "/" + nm_, c, sz, tgrey, .001)
        A.collider_box(T + "/Col" + nm_, c, sz, pmt, .001)
    A.box(T + "/Liner", (0, 0, TRAY_FLOOR + 0.0004), (IX, IY, 0.0008), A.mat("TrayLiner", (.12, .13, .14), .9), .0003)
    return {"phone": PP, "cover": PL, "tray": T}


def post_build(H, spec):
    """Declared mechanism: the snap clips, breakable D6 joints world -> cover at points on the rim's top. Each resists only
    pull-off (transZ upper limit 0, lower -20 mm); every other axis is free (the skirt in the rim locates the cover sideways
    and the rim carries it downward). PhysX breaks a clip when its constraint force exceeds its break force."""
    stage = H["stage"]; p = spec["phone"]; zs = p["cover_seat_z"]
    UsdGeom.Scope.Define(stage, ROOT + "/Clips")
    out = []
    for k, c in enumerate(spec["clips"]):
        lx, ly = c["u"], c["side"] * CLIP_Y
        pw = _w(spec, lx, ly, zs)
        jt = UsdPhysics.Joint.Define(stage, ROOT + f"/Clips/clip_{k}")
        jt.GetBody1Rel().SetTargets([Sdf.Path(PARTS["cover"])])
        prim = jt.GetPrim()
        la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.02); la.CreateHighAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(prim)
        jt.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pw))); jt.CreateLocalRot0Attr(_q(p["yaw_deg"]))
        jt.CreateLocalPos1Attr(Gf.Vec3f(float(lx), float(ly), 0.0)); jt.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        jt.CreateBreakForceAttr(float(c["break_N"])); jt.CreateBreakTorqueAttr(1.0e7)
        jt.CreateJointEnabledAttr(True); jt.CreateCollisionEnabledAttr(True)
        out.append(str(prim.GetPath()))
    return {"clips": out}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Phone" in p: return "phone"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench_mat"
    return None


def _R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def cover_geom(spec, st):
    """The cover's highest corner rise above its seated height (mm), its lowest corner above the seat (mm), its tilt (deg),
    its centre from the tray's middle (mm, along the tray's x and y), its lowest corner above the tray's floor (mm), its
    centre from the phone's centre (mm, horizontal)."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); zs = spec["phone"]["cover_seat_z"]
    corners = [p + R @ np.array([sx * HL, sy * HW, z]) for sx in (-1, 1) for sy in (-1, 1) for z in (0.0, COVER_T)]
    hi = max(float(v[2]) for v in corners[0::2]) - zs; lo = min(float(v[2]) for v in corners[0::2]) - zs
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    t = spec["tray"]; dx, dy = p[0] - t["center_xy"][0], p[1] - t["center_xy"][1]
    lx, ly = _rot(-t["yaw_deg"], dx, dy)
    low = min(float(v[2]) for v in corners)
    c0 = spec["phone"]["center_xy"]
    return 1000.0 * hi, 1000.0 * lo, tilt, 1000.0 * lx, 1000.0 * ly, 1000.0 * (low - t["floor_z"]), 1000.0 * math.hypot(p[0] - c0[0], p[1] - c0[1])


def extra_state(env):
    """30 Hz: cover_rise_mm (its highest corner above its seated height), cover_low_mm (its lowest corner above it),
    cover_tilt_deg, tray_dx_mm / tray_dy_mm (its centre from the tray's middle, along the tray), tray_low_mm (its lowest
    corner above the tray's floor), off_phone_mm (its centre from the phone's centre, horizontal), clips_let_go (latched:
    how many clips' points have come up 0.5 mm, i.e. let go)."""
    sp = env.spec; st = env.part_state("cover")
    hi, lo, tilt, dx, dy, low, off = cover_geom(sp, st)
    freed = getattr(env, "_clips_freed", None)
    if freed is None:
        freed = env._clips_freed = set()
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); zs = sp["phone"]["cover_seat_z"]
    for k, c in enumerate(sp["clips"]):                 # a clip whose point has come up 0.5 mm has let go (an intact one holds it down)
        if k not in freed and float((p + R @ np.array([c["u"], c["side"] * CLIP_Y, 0.0]))[2]) - zs > 0.0005:
            freed.add(k)
    return {"cover_rise_mm": round(hi, 2), "clips_let_go": len(freed), "cover_low_mm": round(lo, 2), "cover_tilt_deg": round(tilt, 2),
            "tray_dx_mm": round(dx, 2), "tray_dy_mm": round(dy, 2), "tray_low_mm": round(low, 2), "off_phone_mm": round(off, 2)}


def audit_extra(env):
    return {"note": "the snap clips are breakable D6 joints world -> cover (transZ limited to <= 0, every other axis free), "
                    "broken by PhysX when their constraint force exceeds their break force. No pose writes to parts."}


def hud(env):
    try:
        hi, lo, tilt = cover_geom(env.spec, env.part_state("cover"))[:3]
        return f"Measured: back cover's edge {hi:+.1f} mm up · tilted {tilt:.1f} deg"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; p = sp["phone"]; t = sp["tray"]
    s = env.part_state("cover"); hi, lo, tilt = cover_geom(sp, s)[:3]
    objs = {"cover": {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(),
                      "size_m": [2 * HL, 2 * HW, COVER_T], "mass_kg": COVER_MASS, "rise_m": round(hi / 1000.0, 5),
                      "camera_island": {"center_local_m": [ISLAND[0], 0.0], "size_m": [ISLAND[1], ISLAND[1], ISLAND[2]],
                                        "note": "a raised block on the cover's top"},
                      "note": "pos = the centre of the cover's underside; local x along the phone's length. A skirt (2 mm "
                              "tall) under it fits inside the frame's rim"}}
    fx = {"phone": {"center_xy": p["center_xy"], "yaw_deg": p["yaw_deg"], "pad_top_z": p["pad_top_z"],
                    "frame_outline_m": [2 * (HL + FRAME_GAP + FRAME_W), 2 * (HW + FRAME_GAP + FRAME_W)], "frame_wall_m": FRAME_W,
                    "seam_m": FRAME_GAP, "frame_top_z": p["cover_top_z"],
                    "rim_outline_m": [2 * (HL - RIM_IN), 2 * (HW - RIM_IN)], "rim_wall_m": RIM_W,
                    "cover_seat_z": p["cover_seat_z"], "cover_top_z": p["cover_top_z"], "camera_island_top_z": p["island_top_z"],
                    "slot_under_cover_edge": {"floor_z": p["slot_floor_z"], "height_m": RIM_H, "overhang_m": RIM_IN,
                                              "note": "all round under the cover's edge, between the frame's base and the cover's "
                                                      "underside, from the side wall's inner face in to the rim's outer face"},
                    "pry_windows": {"u_m": list(WIN_U), "width_m": WIN_W, "sill_z": round(p["slot_floor_z"] + WIN_SILL, 5),
                                    "top_z": round(p["cover_seat_z"] + WIN_TOP, 5),
                                    "note": "openings in the side wall on both long sides, centred at these places along the phone "
                                            "(local x): the only way into the slot"},
                    "note": "held face down in the repair pad's pocket (fixed); local x along its length. The cover is held by "
                            "snap clips on the rim along both long sides, in pairs across the phone: how many pairs, where and "
                            "how strong is not reported"},
          "tray": {"center_xy": t["center_xy"], "yaw_deg": t["yaw_deg"], "inner_m": list(TRAY_IN), "floor_z": t["floor_z"], "rim_z": t["rim_z"]},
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
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service cell would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    t = BT + PAD[2] + BEAD_H + RIM_H
    return {
        "overview": MAIN_CAM,
        "phone": ((0.58, -0.14, t + 0.30), (0.47, 0.06, t), 30.0),          # from above, onto the phone
        "seam": ((0.62, -0.12, t + 0.05), (0.47, 0.05, t), 42.0),           # low from the side, along the seam
    }

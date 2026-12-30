"""Heated-stir setup on a chemistry bench. Task parts are dynamic compound colliders."""
import math
from collections import deque
from statistics import median

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import franka_kin as K
from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "beaker-onto-the-hot-plate"
TITLE = "Beaker onto the hot plate"
GOAL = "Set up a heated stir and switch on the plate."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 115000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the solution is visual; tipped over 10° the beaker counts as spilled"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: fill mass, retention, storage depth, selector spring, direction, cam windows and lid keeper setting."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.95, 1.45), (0.46, -0.02, 0.95), 28.0)
PIP_OFF = (0.12, -0.16, 0.12)
PIP_FOCAL = 35.0
PARTS = {n: ROOT + "/" + n.capitalize() for n in ("beaker", "cover", "bar", "lid", "probe", "knob")}
SEALABLE = {n: n in ("lid", "cover") for n in PARTS}
MECH = ROOT + "/Mech/"
DECLARED_JOINTS = [MECH + n for n in ("Film", "Magnet", "ProbeClip", "Selector")]
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

BK_R, BK_H, BK_LIP = 0.066, 0.185, 0.0025     # the beaker: outer radius, tall, its rim's lip (outward)
BK_STEEL = 0.45                               # the empty beaker (kg); the solution fills it 12.7 kg per metre (visual)
MASS = (1.6, 2.2)                             # hidden: with the solution
BK_MU = 0.45
HP = (0.180, 0.180, 0.110)                    # the hot plate: its top's x, y, its top above the bench
# Allow for camera alignment and contact settling at the stated pose tolerances.
FIT_M = .0002
FIT_DEG = .2
SPILL = 10.0 + FIT_DEG
RETURN_M = .0006
# At 4.5 mm the top of the follower is level with the underside of the ledge.
LOWER_TRACK_M = .0045 - .00015  # contact offset of the two mating surfaces


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.44 + j(0.015), -0.20 + j(0.015)                 # the beaker
    hx, hy = 0.52 + j(0.012), 0.18 + j(0.012)                   # the hot plate
    mass = float(rng.uniform(*MASS))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + HP[2] + BK_H + 0.06, 5),
        "beaker": {"pos": r5([bx, by, BT]), "mass_kg": round(mass, 4)},
        "hot_plate": {"center_xy": r5([hx, hy]), "top_z": round(BT + HP[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["beaker.mass_kg (how full, so how heavy, the beaker is)"],
    }
    spec.update(mat=[.18+j(.008), .25+j(.008)], store=[.28+j(.01), -.31+j(.01)],
                lid_park=[.635+j(.008), -.065+j(.008)], stand=[hx-.205, hy+.125],
                beaker_yaw=149+j(7)+float(rng.choice([-1, 1]))*float(rng.uniform(26,48)),
                lid_yaw=149+j(35), depth=float(rng.uniform(.08,.095)),
                magnet=float(rng.uniform(3,6)), film=float(rng.uniform(8,14)), clip=float(rng.uniform(3,6)),
                spring=float(rng.uniform(6,10)), hand=int(rng.choice([-1,1])),
                angle=float(rng.uniform(90,200)), start=j(25), bar_yaw=j(75))
    spec["entry_deg"] = float(rng.uniform(21, 62))
    spec["exit_offset_deg"] = float(rng.choice([-1, 1]) * rng.uniform(3.9, 4.05))
    spec["keeper_clock"] = int(rng.integers(4))
    spec["hidden"] += ["entry_deg", "exit_offset_deg", "keeper_clock"]
    spec["hidden"] += ["depth", "magnet", "film", "clip", "spring", "hand"]
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


BAR_VERTICES = np.array([(x,y,.004+z) for x,r in
                         ((-.01325,.0022),(-.0105,.004),(.0105,.004),(.01325,.0022))
                         for y,z in _poly(r,16)])


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def add_task(A, spec):
    """Build the housing, ceramic top and filled hollow beaker."""
    h = spec["hot_plate"]; hx, hy = h["center_xy"]; PH = ROOT + "/HotPlate"
    body = A.mat("HotPlateBody", (.88, .89, .90), .4); ceramic = A.mat("CeramicTop", (.92, .92, .90), .2)
    X, Y, Z = HP
    lo, hi = (hx - X / 2 - 0.045, hy - Y / 2 - 0.01, BT), (hx + X / 2 + 0.01, hy + Y / 2 + 0.01, BT + Z - 0.006)
    _hull(A, PH + "/BodyCol", _box(lo, hi), pm=A.pmat("hot_plate", .5, .45)); _hull(A, PH + "/Body", _box(lo, hi), body)
    tlo, thi = (hx - X / 2, hy - Y / 2, BT + Z - 0.006), (hx + X / 2, hy + Y / 2, BT + Z)
    _hull(A, PH + "/TopCol", _box(tlo, thi), pm=A.pmat("ceramic", .45, .4)); _hull(A, PH + "/Top", _box(tlo, thi), ceramic)
    # the beaker: a rigid body, its frame at its bottom's middle
    b = spec["beaker"]; PB = PARTS["beaker"]; m = float(b["mass_kg"])
    fill = 0.006 + (m - BK_STEEL) / 12.67
    bp = S._rigid(A, PB, tuple(float(v) for v in b["pos"]), spec["beaker_yaw"], m)
    UsdPhysics.MassAPI(bp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, fill * 0.5))
    Ixx = m * (3 * BK_R ** 2 + fill ** 2) / 12; Izz = m * BK_R ** 2 / 2
    UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(Ixx, Ixx, Izz))
    bpm = A.pmat("beaker_steel", BK_MU, BK_MU - .05)
    _hull(A, PB + "/BaseCol", _prism(_poly(BK_R, 48), 0, .003), pm=bpm)
    steel = A.mat("BeakerSteel", (.76, .77, .79), .22, .9); sol = A.mat("BufferSolution", (.62, .80, .86), .05)
    mark = A.mat("Graduation", (.30, .31, .33), .5, .6)
    # Split the rim at the notch. The shell below it is continuous.
    ring(A, PB + "/Wall", (0,0), BK_R-.002, BK_R, .003, BK_H-.006, steel, bpm, 48)
    ring(A, PB + "/Rim", (0,0), BK_R-.002, BK_R+BK_LIP, BK_H-.006, BK_H, steel, bpm, 48, skip=0)
    A.box(PB+"/NotchIndex",(BK_R,0,BK_H-.012),(.0005,.004,.009),A.mat("IndexBlue",(.08,.2,.65)),.0001)
    _hull(A, PB + "/Bottom", _prism(_poly(BK_R, 48), 0, .003), steel)
    A.prism(PB + "/Solution", (0.0, 0.0, (fill + 0.003) / 2), BK_R - 0.002, fill - 0.003, sol, 48)
    for k in range(5):                                     # pressed graduation marks (visual)
        z = 0.04 + 0.03 * k
        A.box(PB + f"/Mark{k}", (0.0, -(BK_R + 0.0002), z), (0.018 if k % 2 else 0.010, 0.0005, 0.0012), mark, .0001)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateAngularDampingAttr(1.0)
    add_stir_parts(A, spec)
    return dict(PARTS)


def solid(A, path, pts, look, material):
    mesh = A.hull(path, pts, look)
    A.make_collider(mesh, material, .00015)


def disk(A, path, xy, radius, bottom, top, look, material):
    solid(A, path, _prism(_poly(radius, 48), bottom, top, *xy), look, material)


def ring(A, path, xy, inner, outer, bottom, top, look, material, n=32, skip=None):
    """The apothem of the inner polygon is the usable radius."""
    cx, cy = xy
    for i in range(n):
        if i == skip:
            continue
        pts = []
        for a in ((2*i-1)*math.pi/n, (2*i+1)*math.pi/n):
            for r in (inner/math.cos(math.pi/n), outer):
                pts += [[cx+r*math.cos(a), cy+r*math.sin(a), z] for z in (bottom, top)]
        solid(A, path + f"/S{i}", pts, look, material)


def selector_pos(sp):
    x,y = sp["hot_plate"]["center_xy"]
    return [x-.114,y-.035,BT+HP[2]+.012]


def origin(sp, name):
    x,y = sp["hot_plate"]["center_xy"]
    return {"cover": [x,y,BT+HP[2]+.004], "bar": [*sp["store"],BT+.100-sp["depth"]],
            "probe": [*sp["stand"],BT+.011], "knob": selector_pos(sp)}[name]


def cam_track(A, sp, steel, pm):
    """A radial follower runs on, through and under a fixed interrupted ledge."""
    x, y, z = selector_pos(sp)
    start, hand = sp["start"], sp["hand"]

    def sector(prefix, first, last, bottom, top):
        n = max(1, math.ceil((last - first) / 9.))
        for i in range(n):
            points = []
            for u in (first + (last-first)*i/n, first + (last-first)*(i+1)/n):
                for r in (.013, .0195):
                    dx, dy = _rot(start + hand*u, r, 0)
                    points.extend([(x+dx, y+dy, z+bottom), (x+dx, y+dy, z+top)])
            solid(A, ROOT + "/Cam/" + prefix + str(i), points, steel, pm)

    entry = sp["entry_deg"]
    exit_angle = sp["angle"] + sp["exit_offset_deg"]
    sector("LongShelf", entry+9., exit_angle-4.85, -.014, -.0125)
    sector("ReturnShelf", exit_angle+4.85, 360.+entry-9., -.014, -.0125)
    sector("StartStop", -12., -6., -.0125, -.0075)
    sector("Stop", entry+15., entry+22., -.0125, -.0075)


def lid_keeper(A, sp, metal, pm):
    # The two spring toes of an open-ended glass carrier bear on opposite
    # edges. The raised index tab on its closed end identifies the clocking.
    x, y = sp["lid_park"]
    clock = sp["keeper_clock"] * 90
    spring = A.pmat("keeper_spring", .45, .4)
    elasticity = PhysxSchema.PhysxMaterialAPI.Apply(spring.GetPrim())
    elasticity.CreateCompliantContactStiffnessAttr(1100.)
    elasticity.CreateCompliantContactDampingAttr(4.)

    def block(name, u, v, h, material=pm):
        points = []
        for i in u:
            for j in v:
                dx, dy = _rot(clock, i, j)
                points.extend((x+dx, y+dy, BT+k) for k in h)
        solid(A, ROOT+"/LidRack/"+name, points, metal, material)

    for i, side in enumerate((-1,1)):
        # Keep a crosswise slide between both toes until the rim exits.
        outer = sorted((side*.069, side*.081))
        overhang = sorted((side*.065, side*.081))
        block(f"Rail{i}", (-.002,.046), outer, (0.,.024))
        block(f"Toe{i}", (-.002,.029), overhang, (.0135,.024), spring)
    block("Back", (.073,.084), (-.074,.074), (0.,.019))
    block("IndexPost", (.073,.084), (-.010,.010), (.019,.035))
    block("Index", (.056,.084), (-.010,.010), (.026,.035))
    marker = ROOT+"/LidRack/Warning"
    A.box(marker, (x, y-.090, BT+.001), (.031,.006,.001),
          A.mat("KeeperStrain", (1.,.62,.02), .3, emissive=(2.,.8,.04)), .0001)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(marker)).MakeInvisible()


def add_stir_parts(A, sp):
    steel = A.mat("BrushedMetal", (.59,.65,.68), .3,.8)
    blue = A.mat("BlueEnamel", (.08,.25,.39), .45)
    red = A.mat("HeatMark", (.93,.06,.025), .4)
    white = A.mat("PTFE", (.93,.94,.86), .4)
    glass = A.mat("Borosilicate", (.54,.8,.84), .18, opacity=.68)
    black = A.mat("SelectorBlack", (.055,.06,.065), .45)
    dark = A.mat("DarkMat", (.11,.25,.20), .8)
    pm = A.pmat("parts_metal", .52,.48)
    gp = A.pmat("glass", .48,.4)
    def box(path, lo, hi, look, mat=pm):
        solid(A,path,_box(lo,hi),look,mat)
    x,y,z = origin(sp,"cover")
    ring(A, ROOT+"/CenterRing", (x,y), BK_R+.0015,.072,z-.004,z,steel,pm,48)
    # Cover and stationary rim surround the centring ring.
    C = PARTS["cover"]
    S._rigid(A,C,(x,y,z),0,.13)
    disk(A,C+"/Sheet",(0,0),.082,0,.002,steel,pm)
    box(C+"/PaperLabel",(-.021,-.017,.002),(.021,.017,.0023),white)
    ring(A,ROOT+"/CoverRim",(x,y),.083,.088,z-.004,z+.002,blue,pm,48)
    mx,my=sp["mat"]
    box(ROOT+"/ParkingMat",(mx-.092,my-.092,BT),(mx+.092,my+.092,BT+.002),dark)
    x,y,bottom=origin(sp,"bar")
    disk(A,ROOT+"/Store/Base",(x,y),.020,BT,bottom,blue,pm)
    ring(A,ROOT+"/Store/Wall",(x,y),.014,.018,bottom,BT+.100,blue,pm)
    B=PARTS["bar"]
    S._rigid(A,B,(x,y,bottom),sp["bar_yaw"],.008)
    solid(A,B+"/Rod",BAR_VERTICES.tolist(),white,A.pmat("ptfe",.65,.55))
    # A radially meshed disk around an eccentric through-hole. Local +x marks the tongue.
    L=PARTS["lid"]
    lx,ly=sp["lid_park"]
    lid_keeper(A, sp, steel, pm)
    disk(A,ROOT+"/LidRest",(lx,ly),.032,BT,BT+.009,blue,pm)
    S._rigid(A,L,(lx,ly,BT+.009),sp["lid_yaw"],.09)
    for i in range(48):
        pts=[]
        for a in (2*i*math.pi/48,2*(i+1)*math.pi/48):
            c,s=math.cos(a),math.sin(a)
            extent=-.031*c+math.sqrt(.068**2-(.031*s)**2)
            for r in (.0035/math.cos(math.pi/48),extent):
                pts += [[.031+r*c,r*s,zz] for zz in (0,.003)]
        solid(A,L+f"/Glass{i}",pts,glass,gp)
    # A low annular pilot registers the lid inside the beaker mouth.
    ring(A,L+"/Pilot",(0,0),.0615,.06335,-.0028,0,glass,gp,32)
    box(L+"/Tongue",(.063,-.001,-.004),(.068,.001,.001),blue,gp)
    x,y,z=origin(sp,"probe")
    disk(A,ROOT+"/ProbeStand/Base",(x,y),.021,BT,z,blue,pm)
    ring(A,ROOT+"/ProbeStand/Tube",(x,y),.0035,.0075,z,z+.094,steel,pm)
    P=PARTS["probe"]
    S._rigid(A,P,(x,y,z),0,.018)
    disk(A,P+"/Glass",(0,0),.002,0,.140,glass,gp)
    # Ground glass lead-in centres the shaft as the shoulder comes to rest.
    lead=[[u,v,h] for r,h in ((.002,.1175),(.00335,.120)) for u,v in _poly(r,32)]
    solid(A,P+"/CollarBevel",lead,glass,gp)
    disk(A,P+"/Collar",(0,0),.006,.120,.123,white,gp)
    disk(A,P+"/Head",(0,0),.0055,.136,.140,blue,gp)
    # The stand repeats the probe strain indication where a grasp cannot hide it.
    warning_mat = A.mat("ProbeStrain", (1., .59, .02), .3, emissive=(2., .8, .04))
    band = [(x+dx, y+dy, z+h) for h in (.081,.091) for dx,dy in _poly(.0078,24)]
    faces = [(i,(i+1)%24,(i+1)%24+24,i+24) for i in range(24)]
    A.mesh(ROOT+"/ProbeStand/Warning", band, faces, warning_mat)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(ROOT+"/ProbeStand/Warning")).MakeInvisible()
    # A two-sided slot through the upper layer of the low knob.
    K=PARTS["knob"]
    x,y,z=selector_pos(sp)
    S._rigid(A,K,(x,y,z),sp["start"],.040)
    disk(A,K+"/Rotor",(0,0),.011,-.008,-.003,black,pm)
    for sign in (-1,1):
        y0,y1=(.0014,.0105) if sign>0 else (-.0105,-.0014)
        pts=[(u,v,zz) for u,v in _poly(.011,64) if y0<=v<=y1 for zz in (-.003,0)]
        pts += [(u,sign*.0014,zz) for u in (-.0108,.0108) for zz in (-.003,0)]
        solid(A,K+("/North" if sign>0 else "/South"),pts,black,pm)
    # The protected slot has a centre island and two opposed driving pockets.
    disk(A,K+"/Island",(0,0),.0024,-.003,.001,steel,pm)
    box(K+"/Follower",(.0075,-.00075,-.011),(.018,.00075,-.0095),steel)
    box(K+"/Hub",(.006,-.0016,-.0105),(.010,.0016,-.0065),steel)
    cam_track(A, sp, steel, pm)
    A.box(K+"/Index",(.008,0,-.0028),(.003,.0018,.0003),white,.00005)
    ring(A,ROOT+"/Dial/Bezel",(x,y),.0118,.021,z-.004,z+.0004,steel,pm)
    dx,dy=_rot(sp["start"]+sp["hand"]*sp["angle"],.016,0)
    A.prism(ROOT+"/Dial/Target",(x+dx,y+dy,z+.0007),.0018,.0006,red,16)
    # Witnesses on the bezel show axial spring deflection and side strain.
    for name, offset in (("ShelfWarning", -.012), ("PinWarning", .012)):
        ink = A.mat(name,(1.,.63,.03),.3,0,emissive=(2.,.8,.05))
        if name == "ShelfWarning":
            A.box(ROOT+"/Dial/"+name,(x+offset,y-.017,z+.0009),(.009,.003,.0006),ink,.0001)
        else:
            A.prism(ROOT+"/Dial/"+name,(x+offset,y-.017,z+.0009),.003,.0006,ink,20)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(ROOT+"/Dial/"+name)).MakeInvisible()
    A.prism(ROOT+"/Dial/LampOff",(x-.018,y+.029,z-.009),.005,.003,black,20)
    A.prism(ROOT+"/Dial/LampOn",(x-.018,y+.029,z-.007),.005,.002,
                 A.mat("LitAmber",(.9,.45,.03),.3,0,emissive=(4.,1.6,.1)),20)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(ROOT+"/Dial/LampOn")).MakeInvisible()
    # These visible fracture marks are authored without collision.
    crack=A.mat("CrackedEdge",(.17,.045,.015),.65)
    for path,xyz,size in (
        (ROOT+"/HotPlate/Crack",(sp["hot_plate"]["center_xy"][0]+.079,sp["hot_plate"]["center_xy"][1],BT+HP[2]+.0003),(.002,.082,.0005)),
        (L+"/Crack",(0,0,.0032),(.080,.0015,.0004)),
        (P+"/Crack",(0,0,.1402),(.009,.001,.0004)),
        (K+"/Crack",(0,.005,.0002),(.013,.0015,.0004))):
        A.box(path,xyz,size,crack,.00005)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(path)).MakeInvisible()


def post_build(H, sp):
    stage=H["stage"]
    UsdGeom.Scope.Define(stage, ROOT+"/Mech")
    for name, joint, force in (("cover","Film","film"),("bar","Magnet","magnet"),("probe","ProbeClip","clip")):
        j=UsdPhysics.PrismaticJoint.Define(stage,MECH+joint)
        j.GetBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
        j.CreateAxisAttr("Z")
        j.CreateLocalPos0Attr(Gf.Vec3f(*origin(sp,name)))
        if name=="bar":
            a=math.radians(sp["bar_yaw"])/2
            j.CreateLocalRot0Attr(Gf.Quatf(math.cos(a),0.,0.,math.sin(a)))
        j.CreateLowerLimitAttr(0.)
        j.CreateUpperLimitAttr(.02)
        j.CreateJointEnabledAttr(True)
        j.CreateExcludeFromArticulationAttr(True)
        # A capped downward traction models the film or retainer. Pressure into
        # the seat cannot break a tensile bond. Clear the guide after initial lift.
        d=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(0.)
        d.CreateDampingAttr(10000.)
        d.CreateTargetVelocityAttr(-.05)
        d.CreateMaxForceAttr(float(sp[force]))
    # Centre the twist frame on the operating arc so it stays within +/-180 degrees.
    j=UsdPhysics.Joint.Define(stage,MECH+"Selector")
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["knob"])])
    j.CreateLocalPos0Attr(Gf.Vec3f(*selector_pos(sp)))
    direction=sp["hand"]
    qaxis=Gf.Quatf(math.cos(math.pi/4),0.,-math.sin(math.pi/4),0.)
    az=math.radians(sp["start"]+direction*105)/2
    j.CreateLocalRot0Attr(Gf.Quatf(math.cos(az),0.,0.,math.sin(az))*qaxis)
    j.CreateLocalRot1Attr(qaxis)
    prim=j.GetPrim()
    for axis,lo,hi in (("transY",1,-1),("transZ",1,-1),("rotY",1,-1),("rotZ",1,-1),
                       ("transX",-.0065,0),("rotX",-112,112)):
        lim=UsdPhysics.LimitAPI.Apply(prim,axis)
        lim.CreateLowAttr(lo)
        lim.CreateHighAttr(hi)
        if axis=="rotX":
            stop=(sp["angle"]+7.-105)*direction
            (lim.GetHighAttr() if direction>0 else lim.GetLowAttr()).Set(float(stop))
    for axis,k,damp,force in (("transX",(sp["spring"]+.040*9.81)/.008,32.,100.),
                              ("rotX",0.,10000.,1000.)):
        drive=UsdPhysics.DriveAPI.Apply(prim,axis)
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(k)
        drive.CreateDampingAttr(damp)
        drive.CreateTargetPositionAttr(.006 if axis=="transX" else 0.)
        drive.CreateTargetVelocityAttr(0.)
        drive.CreateMaxForceAttr(force)
    return {"mechanisms":DECLARED_JOINTS}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/LidRack/Toe" in p: return "keeper"
    if "/Cam/" in p: return "cam track"
    if "/HotPlate/Top" in p or "/CenterRing" in p: return "ceramic"
    if "/HotPlate" in p: return "hot plate"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def bk_geom(spec, st):
    c = np.asarray(st["pos"], float)
    axis = _R(st["quat_wxyz"])[:, 2]
    tilt = math.degrees(math.acos(float(np.clip(axis[2], -1., 1.))))
    h = spec["hot_plate"]
    return {"tilt": tilt, "plate_r": float(np.linalg.norm(c[:2] - h["center_xy"])),
            "above_plate": float(c[2] - h["top_z"])}


def angle(q):
    R=_R(q)
    return math.degrees(math.atan2(R[1,0],R[0,0]))


def wrap(a):
    return (a+180.)%360.-180.


def on_contact_wants(a,b):
    return any(n in PARTS for n in (a,b)) and any(n.startswith(("tool:","robot:")) for n in (a,b))


def on_contact(env,a,b,points,friction=()):
    # The platform groups a pair of fingertips under one tool name. Keep the
    # two sides separate before adding their loads so that a pinch cannot cancel.
    if env.tool!="T00" and env.printed.get(env.tool,{}).get("mount")!="finger_pair":
        return
    key=(a,b)
    if not hasattr(env,"_jaw_impulses"):
        env._jaw_impulses={}
    sums=env._jaw_impulses.setdefault(key,np.zeros((2,3)))
    if env.trace:
        last=env.trace[-1]
        axis=_R(last["hand_quat"])[:,1]
        center=np.asarray(last["hand_pos"])
    else:
        center,q=env.hand_pose()
        axis=_R(q)[:,1]
    loc=np.mean([p for p,_ in points],axis=0)
    side=int((loc-center)@axis>0)
    impulse=np.sum([v for _,v in points],axis=0)
    # Contact reports can list the workpiece as either collider. Within
    # a jaw orient subsequent vectors consistently before accumulating.
    if impulse@sums[side]<0:
        impulse=-impulse
    sums[side]+=impulse


def measured_loads(env):
    touches={}
    direct_lid=0.
    direct_knob=0.
    direct_side=0.
    direct_down=0.
    result=dict(ceramic=0.,lid=0.,keeper=0.,probe_pinch=0.,probe_side=0.,probe_down=0.,knob=0.)
    jaws=getattr(env,"_jaw_impulses",{})
    for key,pair in env.contact_tick.items():
        a,b=key.split("|")
        f=np.asarray(pair["net"],float)/8.  # vector on the alphabetically first body
        split=jaws.get((a,b))
        forces=np.array([f]) if split is None or not np.all(np.linalg.norm(split,axis=1)>0) else split*(240./8.)
        # on_contact supplies impulse on collider 0, regardless of its sorted
        # name. Magnitudes above are sign-independent; use recorded signed f for axial load.
        norm=sum(np.linalg.norm(v) for v in forces)
        if "ceramic" in (a,b):
            result["ceramic"]+=max(0.,(-1 if a=="ceramic" else 1)*f[2])
        direct=any(n.startswith(("tool:","robot:")) for n in (a,b))
        if direct:
            target=b if a.startswith(("tool:","robot:")) else a
            if target in PARTS:
                touches[target]=touches.get(target,0.)+norm
        if (a,b) == ("keeper","lid"):
            # Upward load on the retaining toe is the downward load on the glass.
            result["keeper"] = max(0., f[2])
        if "lid" in (a,b):
            result["lid"]=max(result["lid"],norm)
            if direct: direct_lid+=norm
        if "knob" in (a,b):
            result["knob"]=max(result["knob"],norm)
            if direct: direct_knob+=norm
        if "probe" in (a,b):
            if direct and len(forces) == 2:
                # A head supported from below can carry axial load with almost
                # no diametral pressure. Resolve both jaw reactions across it.
                axis = _R(env.trace[-1]["hand_quat"])[:,1] if env.trace else _R(env.hand_pose()[1])[:,1]
                closing = np.abs(forces @ axis)
                if min(closing) > .001:
                    result["probe_pinch"] += sum(closing)
            side=sum(np.linalg.norm(v[:2]) for v in forces)
            down=max(0.,(-1 if a=="probe" else 1)*f[2])
            result["probe_side"]=max(result["probe_side"],side)
            result["probe_down"]=max(result["probe_down"],down)
            if direct:
                direct_side+=side
                direct_down+=down
    for k,v in (("lid",direct_lid),("knob",direct_knob),("probe_side",direct_side),("probe_down",direct_down)):
        result[k]=max(result[k],v)
    env._jaw_impulses={}
    return result,touches


# A single follower bears on the ledge. The vertical reaction on its upper
# face dishes the shelf. The horizontal contact reaction bends the guide pin.
CAM_LIMITS = {"shelf": 17., "pin": 32.}
GLASS_LIMITS = {"keeper": 3., "probe_pinch": 1.5}
DIAL_LIMITS = {**CAM_LIMITS, "knob": 35.}
CAM_WARNINGS = {"shelf": "ShelfWarning", "pin": "PinWarning"}


STAGES=("cover off","stir bar in the beaker","beaker in the ring","lid on","probe in","heat set")


class PartLoadStop(Exception):
    """Cancel the guarded trajectory on a measured local part load."""


def cam_loads(net):
    return {"shelf": max(0., -net[2]), "pin": math.hypot(net[0], net[1])}


def show_cam_strain(env, loads):
    # Hold the indication briefly so it is still visible after a protective stop.
    st = env._stir
    now = env.world.current_time
    for name, marker in CAM_WARNINGS.items():
        if loads[name] >= .55 * CAM_LIMITS[name]:
            st[name + "_until"] = now + .5
        lit = now < st.get(name + "_until", 0.)
        if lit != st.get(name + "_warning", False):
            face = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Dial/"+marker))
            (face.MakeVisible if lit else face.MakeInvisible)()
            if lit:
                env.event("cam_warning", part=name, load_N=round(loads[name], 3))
            st[name + "_warning"] = lit


def unload_dial(env, step):
    # A position hold can keep both the shelf and pin loaded after the guard
    # trips. Give way in the direction of the measured reaction at the dial.
    # Advance the actual arm drives with the ordinary damage sensors running.
    for _ in range(3):
        q = np.asarray(env.robot.get_joint_positions()[:7], float)
        pose, _, _ = K.fk(q)
        force, torque = env.wrist_wrench()
        lever = np.asarray(selector_pos(env.spec)) - env.hand_pose()[0]
        twist = float(np.clip((torque - np.cross(lever, force))[2] * .16, -.04, .04))
        c, s = math.cos(twist), math.sin(twist)
        rot = np.array([[c,-s,0.], [s,c,0.], [0.,0.,1.]])
        tip = pose[:3,:3] @ env.tcp_vec()
        target = pose[:3,3] + tip - rot @ tip + [0.,0.,.0015]
        q_back, ok = K.solve(q, target, rot @ pose[:3,:3])
        env.cmd[:7] = q_back if ok else q
        step(24)
        load = env._stir["window"][-1]
        if all(load[name] < .55 * limit for name, limit in DIAL_LIMITS.items()):
            break


def install_part_guard(env):
    # The p050 planner normally polls its guard after a motion chunk. Its initial
    # easing and post-stop settling can advance several chunks under load. Watch
    # the completed sensor ticks during those phases as well as during travel.
    move_tcp = env.move_tcp
    step = env.step

    def move(tcp_xyz, yaw_deg=0., tilt_deg=0., speed=.10, settle=.25, servo=True, stop_force=None):
        args = (tcp_xyz, yaw_deg, tilt_deg, speed, settle, servo)
        if stop_force is None:
            return move_tcp(*args)

        def check():
            st = env._stir
            if st["guard_load"] > stop_force:
                loads = st["window"][-1]
                dial = any(loads[k] >= .55 * v and loads[k] > stop_force
                           for k, v in DIAL_LIMITS.items())
                raise PartLoadStop(st["guard_load"], dial)

        def guarded_step(n=1):
            # Check the follower reaction between record samples. A hard stop
            # can pass through its warning band in less than one record tick.
            while n > 0:
                phase = env.world.current_time_step_index % 8
                count = min(n, 2, 8 - phase)
                key = "cam track|knob"
                prior = env.contact_tick.get(key)
                before = tuple(prior["net"]) if prior else (0., 0., 0.)
                step(count)
                contacts = env.contact_tick_prev if phase + count == 8 else env.contact_tick
                pair = contacts.get(key)
                if pair:
                    loads = cam_loads((np.array(pair["net"]) - before) / count)
                    show_cam_strain(env, loads)
                    load = max((v for k, v in loads.items() if v >= .55 * CAM_LIMITS[k]), default=0.)
                    if load > stop_force:
                        raise PartLoadStop(load, True)
                check()
                n -= count

        env.step = guarded_step
        try:
            check()
            return move_tcp(*args, stop_force=stop_force)
        except PartLoadStop as stop:
            env.cmd[:7] = env.robot.get_joint_positions()[:7]
            env.cmd_vel[:] = 0.
            load, dial = stop.args
            if dial:
                unload_dial(env, step)
            env._yaw, env._tilt = env.measured_yaw_tilt()
            load = round(float(load), 3)
            remaining = round(float(np.linalg.norm(tcp_xyz-env.tcp())) * 1000., 2)
            env.event("guarded_stop", stopped_by="force", force_source="part_load", force_N=load, remaining_mm=remaining)
            return dict(reached=False, stopped_on_contact=True, stopped_by="force", force_source="part_load",
                        contact_force_N=load, remaining_mm=remaining)
        finally:
            env.step = step

    env.move_tcp = move


def extra_state(env):
    sp=env.spec
    if not hasattr(env,"_stir"):
        env._stir=dict(window=deque(maxlen=3),peaks={},broken=set(),stages=0,pressed=False,
                       released=set(),previous=[False]*6,tracking=False,lamp=False,tilt_max=0.)
        install_part_guard(env)
    st=env._stir
    parts={n:env.part_state(n) for n in PARTS}
    p={n:np.array(v["pos"]) for n,v in parts.items()}
    R={n:_R(v["quat_wxyz"]) for n,v in parts.items()}
    for name,joint in (("cover","Film"),("bar","Magnet"),("probe","ProbeClip")):
        if name not in st["released"] and p[name][2]>origin(sp,name)[2]+.0008:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+joint)).GetJointEnabledAttr().Set(False)
            st["released"].add(name)
            env.event("retainer_released",part=name)
    byaw=angle(parts["beaker"]["quat_wxyz"])
    lyaw=angle(parts["lid"]["quat_wxyz"])
    kyaw=angle(parts["knob"]["quat_wxyz"])
    g=bk_geom(sp,parts["beaker"])
    st["tilt_max"]=max(st["tilt_max"],g["tilt"])
    load,touches=measured_loads(env)
    cam_pair = env.contact_tick.get("cam track|knob", {})
    cam_force = np.asarray(cam_pair.get("net", [0.,0.,0.])) / 8.
    load.update(cam_loads(cam_force))
    show_cam_strain(env, load)
    st["window"].append(load)
    limits=dict(ceramic=sp["beaker"]["mass_kg"]*9.81+30,lid=15.,probe_side=6.,probe_down=12., **GLASS_LIMITS, **DIAL_LIMITS)
    # The local safety circuit becomes active at the warning load. Quiet static
    # loads (including the filled beaker resting on the plate) do not trip it.
    warned = {n: value for n, value in load.items() if value >= .55 * limits[n]}
    st["guard_load"] = max(warned.values(), default=0.)
    keeper_warning = "keeper" in warned
    if keeper_warning != st.get("keeper_warning", False):
        marker = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/LidRack/Warning"))
        (marker.MakeVisible if keeper_warning else marker.MakeInvisible)()
        st["keeper_warning"] = keeper_warning
        if keeper_warning:
            env.event("keeper_warning", load_N=round(load["keeper"],3))
    probe_warning = any(key in warned for key in ("probe_side", "probe_down", "probe_pinch"))
    if probe_warning != st.get("probe_warning", False):
        marker = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/ProbeStand/Warning"))
        (marker.MakeVisible if probe_warning else marker.MakeInvisible)()
        if probe_warning:
            env.event("probe_warning", lateral_N=round(load["probe_side"],3), down_N=round(load["probe_down"],3), pinch_N=round(load["probe_pinch"],3))
        st["probe_warning"] = probe_warning
    if len(st["window"])==3:
        for n,limit in limits.items():
            value=median(x[n] for x in st["window"])
            st["peaks"][n]=max(st["peaks"].get(n,0.),value)
            if value>limit + .001 and n not in st["broken"]:
                st["broken"].add(n)
                parent=PARTS["knob"] if n in CAM_LIMITS else ROOT+"/HotPlate" if n=="ceramic" else PARTS["lid" if n=="keeper" else "probe" if n.startswith("probe_") else n]
                UsdGeom.Imageable(env.stage.GetPrimAtPath(parent+"/Crack")).MakeVisible()
                env.event("overload",part=n,load_N=round(value,2))
    # Use the collision hull itself. A tilted bar may lie anywhere inside the vessel.
    bar_local = (BAR_VERTICES @ R["bar"].T + p["bar"] - p["beaker"]) @ R["beaker"]
    # The cooked rod can settle slightly into the supporting floor or wall.
    # Accept this skin inside the 2 mm wall and 3 mm base, never outside the vessel.
    contact_skin = .001
    bar_in = (np.linalg.norm(bar_local[:,:2],axis=1).max() <= BK_R-.002+contact_skin
              and bar_local[:,2].min() >= .003-contact_skin and bar_local[:,2].max() <= BK_H+FIT_M)
    dx,dy=np.array(sp["stand"])-sp["hot_plate"]["center_xy"]
    target=math.degrees(math.atan2(dy,dx))
    notch=abs(wrap(byaw-target))
    cover=p["cover"]
    parked=(np.linalg.norm(cover[:2]-sp["mat"])<=.009+FIT_M and abs(cover[2]-(BT+.002))<=.002+FIT_M
            and R["cover"][2,2]>=math.cos(math.radians(3+FIT_DEG)))
    seat=(g["plate_r"]<=.0015+FIT_M and abs(g["above_plate"])<=.002+FIT_M and g["tilt"]<=3.+FIT_DEG and notch<=6.+FIT_DEG)
    lid_local=R["beaker"].T@(p["lid"]-p["beaker"])
    tongue=abs(wrap(lyaw-byaw))
    lid_fit=(np.linalg.norm(lid_local[:2])<=.002+FIT_M and abs(lid_local[2]-BK_H)<=.0015+FIT_M and
             R["lid"][:,2]@R["beaker"][:,2]>=math.cos(math.radians(2+FIT_DEG)) and tongue<=3.+FIT_DEG)
    collar=p["probe"]+R["probe"]@[0,0,.120]
    collar_offset=R["lid"].T@(collar-p["lid"])-[.031,0,.003]
    probe_fit=(np.linalg.norm(collar_offset[:2])<=.0015+FIT_M and abs(collar_offset[2])<=.001+FIT_M and
               R["probe"][:,2]@R["lid"][:,2]>=math.cos(math.radians(3.+FIT_DEG)))
    depth=selector_pos(sp)[2]-p["knob"][2]
    turn=(sp["hand"]*(kyaw-sp["start"])+5)%360-5
    prim=env.stage.GetPrimAtPath(MECH+"Selector")
    pressed=depth>=.00065
    if pressed!=st["pressed"]:
        UsdPhysics.DriveAPI(prim,"rotX").GetMaxForceAttr().Set(.010 if pressed else 1000.)
    # Only a follower below the ledge can travel past the upper stop.
    # No virtual angular gate: the lug collides with both lips of each window.
    ready=[parked,bar_in,seat,lid_fit,probe_fit]
    if depth>=LOWER_TRACK_M and all(ready) and st["stages"]>=5:
        st["tracking"]=True
    aligned=abs(wrap(kyaw-sp["start"]-sp["hand"]*sp["angle"]))<=6+FIT_DEG
    healthy=not st["broken"] and st["tilt_max"]<=SPILL
    lamp=bool(st["tracking"] and all(ready) and aligned and abs(depth)<=RETURN_M and healthy)
    if lamp!=st["lamp"]:
        vis=UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Dial/LampOn"))
        (vis.MakeVisible if lamp else vis.MakeInvisible)()
    st["lamp"],st["pressed"]=lamp,pressed
    states=[bool(v) for v in [*ready,lamp]]
    if st["stages"]<6 and all(states[:st["stages"]+1]) and not st["previous"][st["stages"]]:
        env.event("setup_stage",label=STAGES[st["stages"]])
        st["stages"]+=1
    st["previous"]=states
    return dict(robot_touch_N=touches,setup=states,stage_count=st["stages"],lamp=lamp,damage=sorted(st["broken"]),
                loads_N={k:round(v,3) for k,v in load.items()},max_median_N={k:round(v,3) for k,v in st["peaks"].items()},
                bk_tilt_deg=g["tilt"],bk_tilt_max_deg=st["tilt_max"],spilled=st["tilt_max"]>SPILL,
                bk_plate_r_mm=g["plate_r"]*1000,bk_above_plate_mm=g["above_plate"]*1000,
                notch_error_deg=notch,tongue_error_deg=tongue,collar_offset_mm=(1000*collar_offset).tolist(),
                cam_in_lower_track=bool(depth>=LOWER_TRACK_M),knob_down_mm=depth*1000,knob_turn_deg=turn)


def audit_extra(env):
    return {"mechanisms":DECLARED_JOINTS}


def hud(env):
    try:
        g = bk_geom(env.spec, env.part_state("beaker"))
        return f"Measured: beaker {1000 * g['plate_r']:.0f} mm from the hot plate's centre · {1000 * g['above_plate']:+.0f} mm above it · tilt {g['tilt']:.1f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("beaker"); g = bk_geom(sp, st)
    objs = {"beaker": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "radius_m": BK_R,
                       "height_m": BK_H, "rim_lip_m": BK_LIP, "friction": BK_MU, "tilt_deg": round(g["tilt"], 2),
                       "bottom_above_plate_m": round(g["above_plate"], 5), "off_plate_centre_m": round(g["plate_r"], 5),
                       "note": "pos = its bottom's middle; a stainless-steel cylinder 132 mm across and 185 mm tall, its rim "
                               "rolled 2.5 mm outward; how full (how heavy) it is is not reported; tipped over 10 deg it spills"}}
    h = sp["hot_plate"]
    fx = {"hot_plate": {"center_xy": h["center_xy"], "top_z": h["top_z"], "top_size_m": list(HP[:2])},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    for n in ("cover","lid","probe","knob","bar"):
        part=env.part_state(n)
        if n=="bar" and part["pos"][2]<BT+.100 and np.linalg.norm(np.array(part["pos"][:2])-sp["store"])<.019:
            objs[n]={"in_store":True,"axis_yaw_deg":angle(part["quat_wxyz"])}
        else:
            objs[n]={k:np.asarray(part[k]).tolist() for k in ("pos","quat_wxyz")}
    fx.update(mat=[*sp["mat"],BT+.002],store_top=[*sp["store"],BT+.100],
              stand_xy=sp["stand"],selector_rest=selector_pos(sp),
              red_mark_deg=(sp["start"]+sp["hand"]*sp["angle"])%360,
              probe_collar_m=.120,probe_head_m=.136,lid_thickness_m=.003,lid_hole_x_m=.031)
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "storage": ((.280,-.309,BT+.44),(.280,-.310,BT+.035),45.0),
        "assembly": ((.52,.179,BT+.70),(.52,.18,BT+.14),48.0),
        "beaker": ((0.72, -0.52, BT + 0.30), (0.44, -0.20, BT + 0.10), 30.0),
        "hot_plate": ((0.78, -0.08, BT + 0.45), (0.52, 0.18, BT + 0.15), 30.0),
    }

"""Silicon failure analysis. Distances in the fixture drawings are in mm."""
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "cleave-the-witness-coupon"
TITLE = "Cleave a silicon coupon"
GOAL = "Expose the blistered via by cleaving its street and sort both pieces face up."
LEVEL = "hard"
ROOT = S.ROOT
TOOL_NAMES = {"T00": "stock fingers"}
BENCH_Z = BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((.78, -.50, 1.48), (.435, 0., .835), 36.)
PIP_OFF = (.018, -.035, .164)
PIP_FOCAL = 52.
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = IK_SMOOTH = True
STRIPS = ["wafer%d" % i for i in range(4)]
PARTS = {k: ROOT + "/" + k for k in STRIPS}
PARTS.update(barrel=ROOT+"/Barrel", diamond=ROOT+"/Point")
SEALABLE = {k: k in (STRIPS[0], STRIPS[3]) for k in PARTS}
MECH = ROOT + "/Mech/"
DECLARED_JOINTS = [MECH]
CENTRES = [-21, -6, 6, 21]
WIDTHS = [18, 12, 12, 18]
STREETS = [-12, 0, 12]
MASS = .003
# Allow a small registration error at the boundary of a drawn line.
LANE_MM = .6
POSE_MARGIN_MM = .05
LOAD_MARGIN_N = .01
STARTER_MM = 3. - POSE_MARGIN_MM
SCRATCH_TRAVEL_MM = .025
# The loaded slide can settle a few microns sideways during a vertical touch.
SCRATCH_SETTLING_MM = .015


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    fault = int(rng.integers(3))
    def station(x, y, h):
        return [round(a + rng.uniform(-.008, .008), 5) for a in (x, y)] + [BT + h]
    spec = dict(seed=int(seed), task=TASK_ID, units="m", worktop_z=BT,
                robot_base=[0., 0., BT + .012], clear_top_z=.905,
                station=dict(center_xy=[-.02, -.60], top_z=BT+.32, opening=[.25, .15], depth=.27),
                nest=station(.36, .165, .03), bed=station(.48, .058, .04),
                breaker=station(.41, -.075, .04), analysis=station(.335, -.205, .015),
                archive=station(.48, -.205, .015), blister=fault,
                strength=round(rng.uniform(.020, .030), 5), spring=int(rng.choice([855, 1020])) + int(rng.integers(-32, 33)),
                land_mm=(.6, 5.9, 11.2)[int(3*rng.random())],
                cam_zero=round(rng.uniform(-2.2, 2.2), 3), cam_pitch=round(rng.uniform(6., 8.), 3),
                hidden=["blister", "strength", "spring", "land_mm", "cam_zero", "cam_pitch"])

    # The two replaceable carrier inserts are shimmed independently of the rim.
    spec["seats"] = {name: [round(rng.uniform(-3.8, -.7), 3),
                            round(rng.choice([-1, 1])*rng.uniform(2., 3.15), 3)]
                     for name in ("analysis", "archive")}
    spec["hidden"].append("seats")
    # The shipping cassettes take a shallow or a deep keeper. Both have
    # fitting tolerance; their safe withdrawal openings are disjoint.
    fit = rng.uniform(-1., 1.)
    spec["nest_rise_mm"] = round(math.copysign(.73 + .08*abs(fit), fit) + 2.7, 3)
    spec["flake_N"] = round(rng.uniform(3.15, 5.85), 3)
    spec["rib_x_mm"] = round(rng.choice([-1., 1.])*rng.uniform(2., 4.8), 3)
    spec["hidden"].extend(["nest_rise_mm", "flake_N", "rib_x_mm"])
    return spec


def workspace(spec):
    return {"x": [-.35, .95], "y": [-.80, .85], "z": [.795, 1.55]}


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
def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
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


def mm(xyz):
    return tuple(float(v)*.001 for v in xyz)


def block(A, path, pos, size, mat, pm=None, bevel=.15):
    A.box(path, mm(pos), mm(size), mat, bevel*.001)
    if pm is not None:
        A.collider_box(path+"Col", mm(pos), mm(size), pm, .0001)


def coupon(A, sp, gold, silver):
    x, y, z = sp["nest"]
    light = A.mat("Glint", (.75, 1., 1.), .25, emissive=(2., 4., 4.))
    silicon = A.mat("Silicon", (.037, .09, .19), .24, .42)
    via = A.mat("Pits", (.002, .002, .003), .85)
    pad = A.mat("Polish", (.22, .43, .58), .12, .55)
    line = A.mat("Land", (.03, .88, .47), .34, emissive=(.01, .35, .1))
    row = sp["land_mm"]
    pm = A.pmat("silicon", .7, .6)
    for i, k in enumerate(STRIPS):
        p = PARTS[k]
        w = WIDTHS[i]
        prim = S.rigid(A, p, (x + CENTRES[i]*.001, y, z+.00025), 0., MASS)
        m = UsdPhysics.MassAPI(prim)
        m.CreateCenterOfMassAttr(Gf.Vec3f(0., 0., 0.))
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(5e-7, 5e-7, 6e-7))
        block(A, p+"/Die", (0, 0, 0), (w-.02, 30, .5), silicon, pm, .025)
        if i in (0, 3):
            A.prism(p+"/Pad", mm((.85 if i == 3 else -.85, 6.35, .262)), .0076, .000024, pad, 40)
        if i == 0:
            A.hull(p+"/Triangle", [mm((a, b, c)) for a, b in [(-5, -12), (5, -12), (0, -4)] for c in (.25, .29)], gold)
        # The solid web through the cap array is registered to the via row.
        for side in (-1, 1):
            block(A, p+f"/Land{side+1}", (0, row+side*2.35, .308), (w-.1, .18, .01), line)
        for j, street in enumerate(STREETS):
            if i not in (j, j+1):
                continue
            sign = 1 if i == j else -1
            edge = street-CENTRES[i]
            block(A, p+f"/Trace{j}", (edge-sign*.35, 0, .26), (.18, 29, .02), silver)
            for cell in range(12):
                mark = A.box(p+f"/Score{j}_{cell}", mm((edge-sign*.15, -14.75+.5*cell, .30)),
                             mm((.30, .505, .035)), light, .00001)
                UsdGeom.Imageable(mark).MakeInvisible()
            for t in (-1, 1):
                block(A, p+f"/Tick{j}_{t+1}", (edge-sign*1.2, t*13.8, .265), (1.7, .8, .03), gold)
            for n in range(4):
                block(A, p+f"/Cell{j}_{n}", (edge-sign*3.3, -8+2.4*n, .26), (2.7, 1.35, .02), pad)
            glint = A.box(p+f"/Facet{j}", mm((edge-sign*.16, 0, .296)), mm((.3, 29.95, .02)), silver, .000005)
            UsdGeom.Imageable(glint).MakeInvisible()
            # Each strip carries its own half of the metallisation and blister.
            bad = j == sp["blister"]
            for l, (r, h, mat) in enumerate([(3.4, .04, gold), (2.9, .48 if bad else .05, via if bad else silver), (1.25, .52 if bad else .06, gold)]):
                pts = [mm((edge-sign*r*math.cos(a), row+r*math.sin(a), z0))
                       for a in np.linspace(-math.pi/2, math.pi/2, 19) for z0 in (.25, .25+h)]
                A.hull(p+f"/Via{j}_{l}", pts, mat)
            if bad:
                A.collider_box(p+"/Blister", mm((edge-sign*1.15, row, .49)), mm((2.25, 4, .48)), pm, .00008)


def add_task(A, sp):
    steel = A.mat("Brushed", (.47, .53, .60), .32, .65)
    base = A.mat("Anodized", (.055, .13, .18), .36, .5)
    white = A.mat("Ceramic", (.78, .81, .82), .5)
    gold = A.mat("Gold", (.99, .56, .035), .32, .42)
    rubber = A.mat("Soft", (.075, .18, .21), .9)
    pm = A.pmat("fixture", .56, .47)
    bed_pm = A.pmat("bed", 1.2, 1.0)
    for name, width, depth, mat in [("analysis", 82, 64, gold), ("archive", 82, 64, A.mat("Cobalt", (.05, .28, .87), .45)),
                                   ("nest", 94, 90, white), ("bed", 92, 82, base), ("breaker", 112, 66, base)]:
        p = ROOT+"/"+name
        A.xform(p, sp[name])
        h = round((sp[name][2]-BT)*1000)
        dz = 7 if name in sp["seats"] else 5 if name == "breaker" else 0
        block(A, p+"/Base", (0, -16 if name == "nest" else 0, -(h+dz)/2), (width, depth, h-dz),
              white if name in ("analysis", "archive") else mat, bed_pm if name == "bed" else pm, 1.3)
        if name in ("analysis", "archive"):
            depth, pitch = sp["seats"][name]
            insert = A.xform(p+"/Insert", mm((0, 0, depth)))
            UsdGeom.XformCommonAPI(insert).SetRotate(Gf.Vec3f(0., -pitch, 0.))
            block(A, p+"/Insert/Carrier", (0, 0, -1.), (73.8, 55.8, 2.),
                  A.mat("Carrier", (.33, .39, .41), .52), pm, .12)
            # Bright witness lines at either end make the seat plane legible.
            for x in (-26, 26):
                block(A, p+f"/Insert/Datum{x+26}", (x, 0, .006), (.45, 42, .012), white)
            for i in range(4):
                u = (-1)**i
                block(A, p+f"/Rim{i}", (u*39, 0, -1.5) if i < 2 else (0, u*30, -1.5),
                      (4, 64, 11) if i < 2 else (74, 4, 11), mat, pm, .65)
        if name == "nest":
            block(A, p+"/Back", (0, 19, 5), (76, 6, 10), base, pm)
            rise = sp["nest_rise_mm"]
            cover_z = rise + .77 + 2.5
            block(A, p+"/Cover", (0, 5, cover_z), (31, 23, 5), steel, pm)
            # The broad end of the retaining lip doubles as its touch datum.
            lip = .60*rise
            block(A, p+"/Keeper", (0, -21, lip/2), (64, 2, lip), steel, pm, .08)
            block(A, p+"/KeeperEar", (-42, -21, lip/2), (20, 15, lip), gold, pm, .08)
            block(A, p+"/HeightBezel", (-38, -49, 5), (10, 10, 10), base)
            signal = A.mat("LiftLight", (.95, .96, 1.), .2, emissive=(5., 5., 5.))
            lamp = A.prism(p+"/LiftLight", mm((-38, -49, 10.3)), .004, .0005, signal, 24)
            UsdGeom.Imageable(lamp).MakeInvisible()
            for t in (-1, 1):
                block(A, p+f"/Guide{t+1}", (t*33, -8, 2.5), (4, 48, 5), base, pm)
                block(A, p+f"/Stripe{t+1}", (t*14, 5, cover_z+2.55), (1.2, 21, .1), gold)
        if name == "breaker":
            # Transparent chip shields leave a slot for the press and open ends
            # for loading stock sideways. The shoulders carry both shields.
            rib_x = sp["rib_x_mm"]
            guard = A.mat("Shield", (.57, .83, .89), .14, opacity=.22)
            for t in (-1, 1):
                block(A, p+f"/Shoulder{t+1}", (0, t*27.5, 5.5), (100, 5, 21), steel, pm, .6)
                block(A, p+f"/Shield{t+1}", (0, t*19.25, 17.5), (100, 21.5, 3), guard, pm, .45)
                block(A, p+f"/Sight{t+1}", (rib_x, t*13, 19.05), (1.3, 9, .1), gold)
            block(A, p+"/Index", (rib_x, -43, 0), (2.4, 12, 14), gold, pm)
            block(A, p+"/Rib", (rib_x, 0, -2.5), (1.3, 48, 5), steel, pm)
            spring = A.pmat("elastomer", .85, .7)
            api = PhysxSchema.PhysxMaterialAPI.Apply(spring.GetPrim())
            api.CreateCompliantContactStiffnessAttr(6e4)
            api.CreateCompliantContactDampingAttr(50.)
            for t in (-1, 1):
                block(A, p+f"/Rest{t+1}", (rib_x+t*25, 0, -2.7), (47, 46, 4.6), rubber, spring)
                block(A, p+f"/Mark{t+1}", (rib_x, t*27, -4.9), (1.3, 6, .2), gold)
        if name == "bed":
            for t in (-1, 1):
                block(A, p+f"/Post{t+1}", (t*37, -14, 11), (6, 31, 22), steel, pm)
            block(A, p+"/Indicator", (-37, 3, 20), (7, 7, 4), base, pm)
            block(A, p+"/ContactIndicator", (-37, 9, 20), (7, 7, 4), base)
            amber = A.mat("Amber", (1., .35, .02), .22, emissive=(5., 1., 0.))
            lamp = A.prism(p+"/Amber", mm((-37, 3, 22.2)), .0027, .0004, amber, 24)
            UsdGeom.Imageable(lamp).MakeInvisible()
            white_light = A.mat("ContactLight", (.9, .98, 1.), .22, emissive=(3., 4., 4.))
            lamp = A.prism(p+"/PointContact", mm((-37, 9, 22.2)), .0027, .0004, white_light, 24)
            UsdGeom.Imageable(lamp).MakeInvisible()
            block(A, p+"/BandBezel", (-37, 18, 20), (9, 9, 4), base)
            green = A.mat("BandLight", (.05, 1., .14), .22, emissive=(.1, 5., .2))
            lamp = A.prism(p+"/CutLight", mm((-37, 18, 22.2)), .0036, .0004, green, 24)
            UsdGeom.Imageable(lamp).MakeInvisible()
            for i, y in enumerate((-26, -2)):
                block(A, p+f"/Guide{i}", (0, y, 20), (76, 4, 8), steel, pm)
                block(A, p+f"/Way{i}", (0, y, 10.5), (73, 3, 11), base, pm)
    coupon(A, sp, gold, steel)
    scribe_head(A, sp, steel, gold)
    return PARTS


def post_build(H, sp):
    stage = H["stage"]
    UsdGeom.Scope.Define(stage, ROOT+"/Mech")
    head_joints(stage, sp)
    for i in range(3):
        j = UsdPhysics.Joint.Define(stage, MECH+f"Street{i}")
        j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[STRIPS[i]])])
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[STRIPS[i+1]])])
        j.CreateLocalPos0Attr(Gf.Vec3f(WIDTHS[i]*.0005, 0., 0.))
        j.CreateLocalPos1Attr(Gf.Vec3f(-WIDTHS[i+1]*.0005, 0., 0.))
        for ax in ("transX", "transY", "transZ", "rotX", "rotY", "rotZ"):
            lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), ax)
            lim.CreateLowAttr(1.)
            lim.CreateHighAttr(-1.)
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
        j.CreateCollisionEnabledAttr(False)
        j.CreateJointEnabledAttr(True)
    return {"streets": MECH}


def name_of(p):
    for name in ("nest", "bed", "breaker", "analysis", "archive", "Bench"):
        if "/"+name+"/" in p:
            if any("/"+k in p for k in ("Keeper", "Guide", "Post", "Way", "Cover", "Back", "Shield", "Shoulder", "Rim")):
                return "fence"
            if "/Rib" in p: return "rib"
            if "/Rest" in p: return "rest"
            return name.lower()
    return None


def CAMERAS(sp):
    views = {"overview": MAIN_CAM}
    for name, x, y in [("nest", .36, .16), ("bed", .48, .058), ("breaker", .41, -.075),
                     ("analysis", .335, -.205), ("archive", .48, -.205)]:
        views[name] = ((x, y-.001, 1.10), (x, y, .84), 65.)
    for name, x, y in (("analysis", .335, -.205), ("archive", .480, -.205)):
        views[name+"_side"] = ((x, y-.15, .882), (x, y, .813), 36.)
    views["nest_side"] = ((.305, .0066, .898), (.342, .1456, .836), 34.)
    views["rake"] = ((.5, .215, .934), (.48, .058, .84), 34.)
    return views


def privileged_observation(env):
    fx = {k:env.spec[k] for k in ("nest", "bed", "breaker", "analysis", "archive")}
    fx.update(streets_mm=STREETS, pad_local_mm=[.85, 6.35, .25], drive_mm=[4.6, 4.6, 7], free_length_mm=18, rib_width_mm=1.3, breaker_shields_mm=dict(slot=17, underside=16, span=100),
              rails_mm=[[-26, -2], 24, 4], way_clearance_mm=5, tray_inside_mm=[74, 56])
    objs = {}
    for i, k in enumerate(PARTS):
        s = env.part_state(k)
        objs[k] = {"pos":s["pos"], "quat_wxyz":s["quat_wxyz"], "size_m":mm((WIDTHS[i], 30, .5) if i < 4 else (7, 7, 12.5) if i == 4 else (2.5, 2.5, 9))}
    return {"objects": objs, "fixtures": fx}


def on_contact_wants(a, b):
    return (a in STRIPS) != (b in STRIPS)


def on_contact(env, a, b, points, friction=()):
    # The platform sorts names but returns points in collider order. Keep
    # absolute vertical impulse weights, then orient with the pair resultant.
    if a in STRIPS: a, b = b, a
    if not hasattr(env, "loads"): env.loads = []
    for (x, y, z), (_, _, iz) in points:
        if iz:
            env.loads.append((STRIPS.index(b), a, x, y, abs(iz)*30))


def signed_rows(env, rows):
    """Positive down on the silicon. Resolve each pair at its pressure centre."""
    totals = {}
    for i, a, x, y, f in rows:
        totals[i, a] = totals.get((i, a), 0.)+f
    scale = {}
    for (i, a), total in totals.items():
        k = STRIPS[i]
        pair = "|".join(sorted((a, k)))
        # In contact_tick, net is the sum of the eight forces on the first body.
        fz = env.contact_tick[pair]["net"][2]/8
        scale[i, a] = (fz if a < k else -fz)/total
    return [(i, a, x, y, f*scale[i, a]) for i, a, x, y, f in rows]


def axis(s):
    w, x, y, z = s["quat_wxyz"]
    return 1-2*(y*y+z*z), 2*(w*z+x*y)


def pairs(env):
    # Match the recorded N of each pair, before adding distinct contacts.
    for key, tick in env.contact_tick.items():
        yield key.split("|"), round(math.dist(tick["net"], (0., 0., 0.))/8, 3)


def cap_load(env, bodies, rows):
    """Apportion each tool/strip resultant by vertical impulse on the patterned face."""
    totals = {}
    for i, a, x, y, f in rows:
        if not a.startswith(("tool:", "robot:")) or f <= 0:
            continue
        s = bodies[i]
        c, sn = axis(s)
        px, py, _ = s["pos"]
        v = ((y-py)*c-(x-px)*sn)*1000
        total, outside = totals.get((a, STRIPS[i]), (0., 0.))
        totals[a, STRIPS[i]] = total+f, outside+(f if abs(v-env.spec["land_mm"]) > 2.35 else 0.)
    force = 0.
    for (a, b), n in pairs(env):
        key = (b, a) if a in STRIPS else (a, b)
        if key in totals:
            total, outside = totals[key]
            force += n*outside/total
    return force


def follow_cam(env):
    """A roller changes the working span of the point spring along the slide."""
    sp = env.spec
    travel = 1000*(env.part_state("barrel")["pos"][1]-sp["bed"][1])+15
    phase = math.pi*(travel-sp["cam_zero"])/sp["cam_pitch"]
    k = round(sp["spring"]*4.6**(math.sin(phase)**2))
    if k != getattr(env, "cam_rate", None):
        j = env.stage.GetPrimAtPath(MECH+"diamond")
        UsdPhysics.DriveAPI.Get(j, "transZ").GetStiffnessAttr().Set(float(k))
        env.cam_rate = k


def check_scratch(env, previous, point, load, raw_load):
    """Measure only the part of a loaded path that lies outside the chosen lane."""
    street = env.spec["blister"]
    centre = STREETS[street]
    next_origin = None
    for side in (-1, 1):
        boundary = centre + side*(LANE_MM + POSE_MARGIN_MM)
        a = side*(previous[0]-boundary)
        b = side*(point[0]-boundary)
        if max(a, b) <= 0:
            continue
        start, end = previous, point
        if min(a, b) <= 0:
            fraction = a/(a-b)
            crossing = (boundary, previous[1]+fraction*(point[1]-previous[1]))
            if a <= 0:
                start = crossing
            else:
                end = crossing
        origin = env.scratch_origin if a > 0 and env.scratch_origin is not None else start
        travel = math.dist(origin, end)
        if travel > SCRATCH_TRAVEL_MM + SCRATCH_SETTLING_MM:
            env.spoiled = True
            env.event("stray_scratch", street=street, origin_uv_mm=origin, end_uv_mm=end,
                      point_uv_mm=point, travel_mm=travel,
                      travel_limit_mm=SCRATCH_TRAVEL_MM + SCRATCH_SETTLING_MM,
                      lane_error_mm=max(abs(u-centre) for u, _ in (origin, end)),
                      load_N=load, point_N=raw_load)
            return
        if b > 0:
            next_origin = origin
    env.scratch_origin = next_origin


def show_lamp(env, path, lit):
    lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+path))
    if lit:
        lamp.MakeVisible()
    else:
        lamp.MakeInvisible()


def scoring(env, bodies, rows):
    # Resolve diamond normal impulses over all strips, including a split contact
    # on the two lips of a street. A row spans eight 240 Hz physics steps.
    f = sum(v for (a, b), v in pairs(env) if a == "diamond" and b in STRIPS)
    env.normal = getattr(env, "normal", [0., 0.])[-2:]+[f]
    load = sorted(env.normal)[1]
    if not hasattr(env, "groove"):
        env.scratch_origin = None
        env.groove = None
        env.progress = [0., 0., 0.]
        env.spoiled = False
        env.warning = False
        env.point_contact_lit = False
        env.scratch_last = None
    flake = env.spec["flake_N"]
    low, high = .425*flake, .655*flake
    # The carriage's preloaded leaf snaps over at first cutting
    # pressure and resets on lift-off. The reaction drops at the wrist
    # through the existing barrel drive, independently of the point spring.
    engaged = getattr(env, "detent_engaged", False)
    if (not engaged and load >= .55*flake) or (engaged and load < .10):
        engaged = not engaged
        env.detent_engaged = engaged
        drive = UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(MECH+"barrel"), "transZ")
        drive.GetTargetPositionAttr().Set(.003 if engaged else .018)
        show_lamp(env, "/bed/CutLight", engaged)
        env.event("carriage_click" if engaged else "carriage_reset", point_N=load)
    lit = load >= .55*low
    if lit != env.point_contact_lit:
        show_lamp(env, "/bed/PointContact", lit)
        env.point_contact_lit = lit
    if load > high and not env.warning:
        env.warning = True
        UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/bed/Amber")).MakeVisible()
        env.event("overrange", normal=load)
    if f < .01 or load < low - LOAD_MARGIN_N:
        env.groove = None
        env.scratch_origin = None
        env.scratch_last = None
    else:
        # Keep one material frame per connected piece, including after a break.
        frame = 1
        if env.broken:
            hit = max((n, STRIPS.index(b)) for (a, b), n in pairs(env) if a == "diamond" and b in STRIPS)[1]
            left = max([0]+[j+1 for j in env.broken if j < hit])
            right = min([3]+[j for j in env.broken if j >= hit])
            frame = min(right, max(left, frame))
        if getattr(env, "point_frame", frame) != frame:
            env.scratch_origin = env.scratch_last = env.groove = None
        env.point_frame = frame
        s = bodies[frame]
        px, py, pz = s["pos"]
        x, y, z = env.part_state("diamond")["pos"]
        dx, dy, dz = x-px, y-py, z-pz
        w, qx, qy, qz = s["quat_wxyz"]
        u = CENTRES[frame] + 1000*(dx*(1-2*(qy*qy+qz*qz)) + 2*dy*(qx*qy+w*qz) + 2*dz*(qx*qz-w*qy))
        depth = 15 + 1000*(2*dx*(qx*qy-w*qz) + dy*(1-2*(qx*qx+qz*qz)) + 2*dz*(qy*qz+w*qx))
        j = min(range(3), key=lambda i:abs(u-STREETS[i]))
        valid = abs(u-STREETS[j]) <= LANE_MM + POSE_MARGIN_MM
        on_bed = any(a == "bed" for _, a, _, _, _ in rows) and abs(pz-env.spec["bed"][2]-.00025) <= (.6+POSE_MARGIN_MM)*.001
        up = 1-2*sum(q*q for q in s["quat_wxyz"][1:3]) >= math.cos(math.radians(5.1))
        last = env.groove
        point = (u, depth)
        if load > low + LOAD_MARGIN_N and not env.spoiled:
            if env.scratch_last is not None:
                check_scratch(env, env.scratch_last, point, load, f)
            env.scratch_last = point
        else:
            env.scratch_last = env.scratch_origin = None
        start = None
        if engaged and load <= high + LOAD_MARGIN_N and valid and up and on_bed and not env.broken:
            if last and last[3] == j and last[4] is not None and -.12 <= depth-last[1] <= .62:
                start = last[4]
            elif -.15-POSE_MARGIN_MM <= depth <= .60+POSE_MARGIN_MM:
                start = depth
            if start is not None:
                old = env.progress[j]
                env.progress[j] = max(old, depth-start)
                for cell in range(min(12, int(old*2)), min(12, int(env.progress[j]*2))):
                    for k in (j, j+1):
                        p = PARTS[STRIPS[k]]+f"/Score{j}_{cell}"
                        UsdGeom.Imageable(env.stage.GetPrimAtPath(p)).MakeVisible()
                if env.progress[j] >= STARTER_MM and j not in env.scored:
                    env.scored.add(j)
                    env.event("starter", street=j, stroke_mm=env.progress[j], normal=load)
        env.groove = (u, depth, valid, j, start)
    return dict(point_N=f, normal_N=load, stroke_mm=list(env.progress), off_track=env.spoiled,
                point_frame=getattr(env, "point_frame", 1), point_contact_lit=lit, cut_lit=engaged,
                point_uv_mm=list(env.groove[:2]) if env.groove and load >= low else None)


def extra_state(env):
    if not hasattr(env, "broken"):
        env.broken = []
        env.scored = set()
        env.history = [[0., 0., 0.]]*2
    rows, env.loads = getattr(env, "loads", []), []
    bodies = [env.part_state(k) for k in STRIPS]
    if not getattr(env, "nest_clear", False):
        _, y, z = env.spec["nest"]
        env.nest_clear = y - sum(s["pos"][1] for s in bodies)/4 >= .02195
        rise = max(s["pos"][2] for s in bodies)-z-.00025
        # The optical switch has a release differential, so vibration at the
        # leading edge cannot erase a warning before the next camera request.
        fraction = .45 if getattr(env, "lift_lit", False) else .55
        lit = not env.nest_clear and rise*1000 >= fraction*env.spec["nest_rise_mm"]
        if lit != getattr(env, "lift_lit", False):
            show_lamp(env, "/nest/LiftLight", lit)
            env.lift_lit = lit
            if lit:
                env.event("lift_witness", rise_mm=rise*1000)
    rows = signed_rows(env, rows)
    follow_cam(env)
    score = scoring(env, bodies, rows)
    score["cap_N"] = cap_load(env, bodies, rows)
    moments = []
    down = support = 0.
    for _, a, x, y, f in rows:
        if a in ("rest", "rib"): support -= f
        elif a.startswith(("tool:", "robot:")): down += f
    for j in range(3):
        if j in env.broken:
            moments.append(0.)
            continue
        s = bodies[j]
        c, sn = axis(s)
        px, py, pz = s["pos"]
        left = max([-1]+[k for k in env.broken if k < j])
        right = min([3]+[k for k in env.broken if k > j])
        sides = [0., 0.]
        for i in range(left+1, right+1):
            x, y, _ = bodies[i]["pos"]
            arm = (x-px)*c+(y-py)*sn-WIDTHS[j]*.0005
            sides[int(i > j)] += arm*MASS*9.81*(1 if i > j else -1)
        for i, a, x, y, f in rows:
            if left < i <= right:
                arm = (x-px)*c+(y-py)*sn-WIDTHS[j]*.0005
                sides[int(i > j)] += arm*f*(1 if i > j else -1)
        # At static equilibrium either side gives the same internal moment.
        # Demand opening on both sides to reject inertial knocks and lifts.
        moments.append(min(sides))
    env.history = env.history[-2:]+[moments]
    med = [sorted(v)[1] for v in zip(*env.history)]
    for j, m in enumerate(med):
        if j not in env.broken and m >= (env.spec["strength"] if j in env.scored else .070):
            UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+f"Street{j}")).GetJointEnabledAttr().Set(False)
            env.broken.append(j)
            for i in (j, j+1):
                UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS[STRIPS[i]]+f"/Facet{j}")).MakeVisible()
            env.event("fracture", street=j, moment=m, support=support, load=down)
    return dict(**score, lift_lit=getattr(env, "lift_lit", False), moment=med, instant=moments, broken=list(env.broken), load=down, support=support)


def scribe_head(A, sp, steel, gold):
    # The drawing datum on the cross-slide is the top of its square drive.
    x, y, z = sp["bed"]
    pm = A.pmat("slide", .24, .18, "min")
    for key, h, mass in [("barrel", 22, .024), ("diamond", 4, .006)]:
        p = PARTS[key]
        prim = S.rigid(A, p, (x, y-.014, z+h*.001), 0., mass)
        if key == "diamond":
            # Resolve the thin silicon contact even on an overloaded stroke.
            PhysxSchema.PhysxRigidBodyAPI(prim).GetSolverPositionIterationCountAttr().Set(96)
        m = UsdPhysics.MassAPI(prim)
        m.CreateCenterOfMassAttr(Gf.Vec3f(0., 0., -.006 if key == "barrel" else .004))
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(2.e-6, 2.e-6, 2.e-6))
    p = PARTS["barrel"]
    # Cutaway view of the slide below the two ways. The D6 models its
    # telescoping bearings and vertical return spring.
    for side in (-1, 1):
        block(A, p+f"/Beam{side+1}", (side*2., 0, -8.5), (1.4, 32, 1.8), steel)
    block(A, p+"/Drive", (0, 0, -3.5), (4.6, 4.6, 7), gold, pm)
    block(A, p+"/Collar", (0, 0, -8.5), (7, 7, 3), steel, pm)
    A.prism(p+"/Sleeve", mm((0, 0, -11)), .0026, .003, steel, 32)
    A.collider_box(p+"/SleeveCol", mm((0, 0, -11)), mm((4.5, 4.5, 3)), pm, .0001)
    p = PARTS["diamond"]
    A.prism(p+"/Stem", mm((0, 0, 5.5)), .00125, .007, steel, 24)
    A.prism(p+"/Point", mm((0, 0, 1)), .00032, .002, A.mat("Diamond", (.42, .94, 1.), .12), 20, r_top=.00125)
    A.collider_box(p+"/TipCol", mm((0, 0, .7)), mm((.76, .26, 1.4)), A.pmat("stone", .08, .05, "min"), .00006)
    A.collider_box(p+"/StemCol", mm((0, 0, 5.2)), mm((2.2, 2.2, 6.8)), pm, .0001)


def head_joints(stage, sp):
    x, y, z = sp["bed"]
    for name in ("barrel", "diamond"):
        j = UsdPhysics.Joint.Define(stage, MECH+name)
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
        if name == "barrel":
            j.CreateLocalPos0Attr(Gf.Vec3f(x, y-.014, z+.022))
            linear = [(-.017, .017, 0., 14., 0.), (-.007, .007, 0., 14., 0.), (-.009, 0., 140., 5., .018)]
        else:
            j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["barrel"])])
            j.CreateLocalPos0Attr(Gf.Vec3f(0., 0., -.018))
            linear = [None, None, (0., .005, sp["spring"], 3., 0.)]
        j.CreateLocalPos1Attr(Gf.Vec3f(0., 0., 0.))
        for axis, params in zip(("transX", "transY", "transZ", "rotX", "rotY", "rotZ"), linear+[None]*3):
            lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
            lo, hi = (1., -1.) if params is None else params[:2]
            lim.CreateLowAttr(lo)
            lim.CreateHighAttr(hi)
            if params:
                d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
                d.CreateTypeAttr("force")
                d.CreateStiffnessAttr(float(params[2]))
                d.CreateDampingAttr(params[3])
                d.CreateTargetPositionAttr(params[4])
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
        j.CreateCollisionEnabledAttr(False)
        j.CreateJointEnabledAttr(True)

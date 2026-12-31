"""Twin-arm component forming bench. SI throughout except local drawings in mm."""
import math

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "form-the-resistor-leads"
TITLE = "Form the leads of a resistor"
GOAL = "Form, gauge and seat both ceramic resistors on their numbered footprints before soldering."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.12, -0.42, 1.54), (0.37, -0.065, 0.90), 31.)
PIP_OFF = (0.040, -0.105, 0.058)
PIP_FOCAL = 51.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FRICTION_ANCHORS = FAST_CONTACTS = IK_SMOOTH = True
IDS = ("R1", "R2")
SIDES = {"W": -1, "E": 1}
PARTS = {r + ext: ROOT + "/" + r + "/" + (ext or "Case") for r in IDS
         for ext in [""] + [s + str(i) for s in SIDES for i in range(4)]}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [ROOT + "/" + r + "/Wire" for r in IDS]
YIELD = .022
PANEL = ROOT + "/Monitor"
LOAD_VIEW = ((.625, -.105, .973), (.625, -.10, .801), 39.)
LIMITS = {prefix+r+side: limit for prefix,limit in (("",.018),("b",12.))
          for r in IDS for side in SIDES}


def make_spec(seed, variant=None):
    rng = np.random.default_rng(81300 + int(seed))
    def jitter():
        return round(float(rng.uniform(-.007, .007)), 5)
    nx, ny = .428 + jitter(), .010 + jitter()
    tx, ty = .292 + jitter(), -.175 + jitter()
    bx, by = .477 + jitter(), -.174 + jitter()
    sites, lots = {}, {}
    for i, r in enumerate(IDS):
        length = int(rng.choice([12, 14] if i == 0 else [16, 18]))
        reach = int(rng.choice([7, 8] if i == 0 else [8, 9]))
        sites[r] = {"length": length*.001, "pitch": (length+2*reach)*.001,
                    "tray": [tx, ty+i*.046, .835], "nest": [nx + (i-.5)*.094, ny, .900],
                    "board": [bx, by+i*.046, .856], "gauge": [bx-.084, by+i*.046, .856]}
        lots[r] = {s: round(float(rng.uniform(5,12)), 3) for s in SIDES}
    return {"seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT,
        "robot_base": [0., -.32, .812], "clear_top_z": .954,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "sites": sites, "recovery_deg": lots, "hidden": ["recovery_deg"]}


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]})
    finally:
        S.ROOT = saved_root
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
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.085, .145, .17), .7, .12)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, 0.0, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0,x1,y0,y1]}


def post_build(H, spec):
    from robodiy_sim import bimanual
    info = bimanual.add_second_arm(H, spec, None)
    # The service builds one API after settling the cell. There is no
    # per-command scene hook in 0.5.0. Bind the interlock to this cell's
    # controller only, leaving the platform methods and physics intact.
    base = bimanual.BimanualAPI

    class BenchAPI(base):
        def __init__(self, env, *args, **kwargs):
            bimanual.BimanualAPI = base
            super().__init__(env, *args, **kwargs)
            if env.H is H:
                for name in ("move_hand", "move_joints", "set_jaws", "wait"):
                    setattr(self, name, guarded(self, getattr(self, name)))

    bimanual.BimanualAPI = BenchAPI
    return info


class LoadPause(Exception):
    """Unwind the current trajectory, including any pending replan."""


def guarded(api, command):
    from functools import wraps
    from inspect import signature
    from robodiy_sim.env import LOG_EVERY
    env = api._env
    name = command.__name__

    @wraps(command)
    def run(*args, **kwargs):
        step = env.step
        # Finish the warning tick (trace, contacts and render), but never
        # start another one for this request, even in a long settling hold.
        def advance(n=1):
            while n > 0:
                count = min(n, LOG_EVERY - env.world.current_time_step_index % LOG_EVERY)
                step(count)
                n -= count
                if env.new_warnings:
                    raise LoadPause

        env.new_warnings = []
        env.step = advance
        try:
            return command(*args, **kwargs)
        except LoadPause:
            q = np.asarray(env.robot.get_joint_positions(), float)
            env.cmd_vel[:] = 0.
            # Cancel only the interrupted drive. Keep a carrying grip and
            # the inactive arm's targets. No pose write or automatic retreat.
            if name == "set_jaws":
                env.cmd[7:] = q[7:]
            elif name != "wait":
                env.cmd[:7] = q[:7]
                env.sync_yaw()
            sites = env.new_warnings
            env.event("load_pause", arm=env.arm, command=name, sites=sites)
            reply = dict(ok=False, reached=False, stopped_by="load_warning",
                         reason="Amber load warning at " + ", ".join(sites) + ". Command cancelled.",
                         tcp_xyz=env.tcp().round(5).tolist(), joints_rad=q[:7].round(5).tolist(),
                         measured_opening_m=env.jaw_opening())
            params = dict(signature(command).bind(*args, **kwargs).arguments)
            if "q" in params:
                params["q"] = np.asarray(params["q"]).tolist()
            return api._log(name, params, reply)
        finally:
            env.step = step
    return run


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 2 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]



def CAMERAS(spec):
    return {"overview": MAIN_CAM, "loads": LOAD_VIEW,
            "stock": ((.292,-.152,1.015),(.292,-.152,.835),43.),
            "card": ((.477,-.151,1.036),(.477,-.151,.856),43.),
            "gauges": ((.393,-.151,1.036),(.393,-.151,.856),43.),
            "forming": ((.428,.010,1.15),(.428,.010,.90),45.),
            **{"profile"+str(i+1): ((x,-.124,.899),(x,.01,.894),55.)
               for i,x in enumerate([.381,.475])}}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def name_of(p):
    for label in ("Nest", "Gauge", "Tray", "Card", "Bench", "Land", "Stand"):
        if "/"+label in p:
            return label.lower() + p.split("/"+label)[1].split("/")[0]
    return None


def mm(x):
    return np.asarray(x, float)*.001


def solid(A, path, center, size, mat, pm, radius=.15):
    A.box(path, mm(center), mm(size), mat, radius*.001)
    A.collider_box(path+"Col", mm(center), mm(size), pm, .00009)


def spans(site):
    return [(site["pitch"]-site["length"])/2, .002, .002, .014]


def bend_path(key):
    return ROOT+"/"+key[:2]+"/Wire"+key[2:]


def yield_angle(spec, key):
    # Degrees of elastic travel to yield. The outside links see successively
    # less moment for a force applied near the wire end.
    # Calibrated for a wipe 12 mm from the first hinge. The downstream
    # hinges unload from a fraction of yield, so these are not weights
    # summing to one.
    share = (.55, .365, .31)[int(key[-1])-1]
    return spec["recovery_deg"][key[:2]][key[2]] * share


def resistor(A, sp, r, paint, ink, tin):
    f = sp["sites"][r]
    cen = np.array(f["tray"]) + [0,0,.0001]
    p = PARTS[r]
    root = UsdGeom.Xform.Define(A.stage, ROOT+"/"+r).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root)
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64)
    pa.CreateSolverVelocityIterationCountAttr(12)
    pa.CreateSleepThresholdAttr(0.)
    c = S.rigid(A, p, cen, 0., .008)
    UsdPhysics.MassAPI(c).CreateDiagonalInertiaAttr(Gf.Vec3f(1.e-6, 2.e-6, 2.e-6))
    solid(A,p+"/Ceramic",(0,0,0),(f["length"]*1000,10,10),paint,A.pmat("Ceramic",.65,.54),.35)
    mark(A,p,0,0,5.03,r,ink)
    wire = A.pmat("Tin",.12,.09,combine="min")
    for side, sign in SIDES.items():
        d = sign * f["length"]/2
        parent, arm = p, d
        A.prism(p+"/End"+side,(d,0.,0.),.002,.00025,tin,24,axis="X")
        for i,l in enumerate(spans(f)):
            key = r+side+str(i)
            link = PARTS[key]
            start = cen+[d,0.,0.]
            b = S.rigid(A,link,start,0.,l*.011)
            m = UsdPhysics.MassAPI(b)
            m.CreateCenterOfMassAttr(Gf.Vec3f(sign*l/2,0.,0.))
            m.CreateDiagonalInertiaAttr(Gf.Vec3f(1.e-8,5.e-8,5.e-8))
            A.prism(link+"/Tin",(sign*l/2,0,0),.0006,l+.00008,tin,16,axis="X")
            A.collider_box(link+"/Col",(sign*l/2,0,0),(l,.0012,.0012),wire,.00006)
            j = UsdPhysics.RevoluteJoint.Define(A.stage,bend_path(key))
            j.CreateBody0Rel().SetTargets([parent])
            j.CreateBody1Rel().SetTargets([link])
            j.CreateAxisAttr("Y")
            j.CreateLocalPos0Attr(Gf.Vec3f(arm,0,0))
            j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
            j.CreateCollisionEnabledAttr(False)
            limit = 12. if i==0 else 142.
            j.CreateLowerLimitAttr(-limit)
            j.CreateUpperLimitAttr(limit)
            drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
            drive.CreateTypeAttr("force")
            drive.CreateTargetPositionAttr(0.)
            drive.CreateStiffnessAttr(.032*math.pi/180 if not i else YIELD/yield_angle(sp,key))
            drive.CreateDampingAttr(.0004*math.pi/180)
            drive.CreateMaxForceAttr(YIELD)
            parent, arm = link, sign*l
            d += arm


def mark(A,p,x,y,z,r,mat):
    # Screen-printed digits in the same orientation as the card.
    for k in ("bc" if r=="R1" else "abged"):
        u,v = {"a":(0,2),"b":(1,1),"c":(1,-1),"d":(0,-2),"e":(-1,-1),"g":(0,0)}[k]
        A.box(p+"/Id"+k,mm([x+u,y+v,z]),mm([.51,2.4,.06] if u else [2.45,.51,.06]),mat,.00001)


def add_monitor(A, dark, white, gold, ink):
    # Flush visual panel, outside the fixtures. West/east pairs for the
    # seals (white surround) and lands (gold), one numbered row per part.
    A.xform(PANEL, LOAD_VIEW[1])
    A.box(PANEL+"/Face", (0,0,-.0004), mm([78,38,1]), dark, .0002)
    lamps = {"Amber": A.mat("Amber", (1.,.34,.002), emissive=(1.,.22,.002)),
             "Red": A.mat("Red", (.95,.004,.002), emissive=(1.,.002,.001))}
    for r,y in zip(IDS,(8,-8)):
        mark(A,PANEL+"/"+r,-33,y,.2,r,white)
        for prefix,x,mat in (("",-13,white),("b",20,gold)):
            for side,d in SIDES.items():
                path = PANEL+"/"+prefix+r+side
                cx = x+6.5*d
                A.box(path+"Ring",mm([cx,y,.23]),mm([11,11,.2]),mat,.00004)
                A.box(path+"Off",mm([cx,y,.4]),mm([9,9,.2]),ink,.00004)
                for color,paint in lamps.items():
                    lamp = A.box(path+color,mm([cx,y,.65]),mm([9,9,.2]),paint,.00004)
                    UsdGeom.Imageable(lamp).MakeInvisible()


def add_task(A, spec):
    white = A.mat("Ivory",(.89,.86,.74),.44)
    ink = A.mat("Ink",(.01,.016,.024),.72)
    tin = A.mat("SatinTin",(.69,.72,.74),.29,.64)
    blue = A.mat("ESD",(.045,.18,.4),.49)
    gold = A.mat("Gold",(.92,.51,.08),.26,.6)
    card = A.mat("Mask",(.012,.24,.122),.51)
    dark = A.mat("Slate",(.055,.08,.115),.53,.22)
    pm = A.pmat("Workholding",.48,.39)
    slip = A.pmat("Guide",.14,.1,combine="min")
    for i,r in enumerate(IDS):
        f = spec["sites"][r]
        resistor(A,spec,r,white,ink,tin)
        h = f["length"]*500
        a = f["pitch"]*500
        for name in ("tray","nest","board","gauge"):
            p = ROOT + "/" + ("Card" if name=="board" else name.title()) + r
            A.xform(p, f[name])
            def box(key,c,sz,m=dark,phys=pm):
                solid(A,p+"/"+key,c,sz,m,phys)
            if name=="tray":
                box("Base",[0,0,-21],[84,46,28],blue)
                box("Bed",[0,0,-6],[2*h,12,2],dark)
                for s,d in SIDES.items():
                    box("Rim"+s,[d*40,0,-1],[4,46,12],blue)
                    box("Fence"+s,[0,d*19,-1],[76,8,12],blue)
                mark(A,p,-32,19,5.05,r,white)
            elif name=="nest":
                box("Base",[0,0,-61],[92,65,78],dark)
                box("Seat",[0,0,-13.5],[2*h-2,12,17],tin)
                for s,d in SIDES.items():
                    box("End"+s,[d*(h+1.05),0,-4.75],[1.5,12,4.5],tin,slip)
                    # A window in each rear cheek gives 5 mm of side access.
                    box("Lintel"+s,[d*(h+.95),4.15,3.25],[1.7,3.3,1.5],tin,slip)
                    box("Web"+s,[d*(h-.98),5.82,2.65],[2.04,1.08,2.7],tin,slip)
                    box("Flange"+s,[d*(h+.12),5.6,3.25],[.6,.6,1.5],tin,slip)
                    box("Tie"+s,[d*h,0,-6],[1.4,11,2],tin,slip)
                    for j in (-1,1):
                        box("Ear"+s+str(j+1),[d*(h-1),j*6.38,-2.85],[1.8,2.2,8.7],tin,slip)
                    box("Scale"+s,[d*a,9,-14],[12,1,16],ink)
                    for k in range(-4,5):
                        A.box(p+"/Tick"+s+str(k+4),mm([d*a+k,8.46,-14]),mm([.18,.08,15 if not k else 6]),gold if not k else white,.000015)
                mark(A,p,0,-18,-21.94,r,white)
                for d in (-1,1):
                    for j in (-1,1):
                        pin = p+"/Bolt"+str(d+1)+str(j+1)
                        A.prism(pin,mm([37*d,24*j,-21.99]),.0035,.0001,tin,20)
                        A.prism(pin+"Socket",mm([37*d,24*j,-21.92]),.0017,.00008,ink,6)
            else:
                check = name=="gauge"
                depth = 10 if check else .6
                v = 4.5 if check else 2.
                mat = tin if check else card
                for s,d in SIDES.items():
                    box("Rail"+s,[d*31,0,(-56-depth)/2],[6,46,56-depth],dark)
                    box("Field"+s,[0,d*(23+v)/2,-depth/2],[68,23-v,depth],mat)
                for j,(l,u) in enumerate([(-34,-a-1.3),(-a+1.3,a-1.3),(a+1.3,34)]):
                    if check:
                        pts = [mm([x,y,z]) for z,b in [(-10,0),(-1,0),(0,.9)]
                               for x in (l+b,u-b) for y in (-v,v)]
                        A.make_collider(A.hull(p+"/Slot"+str(j),pts,tin),slip,.00006)
                    else:
                        solid(A,ROOT+"/Land"+r+"/Bridge"+str(j),1000*np.array(f[name])+[(l+u)/2,0,-.3],[u-l,2*v,.6],white,slip,.05)
                if not check:
                    for s,d in SIDES.items():
                        for j in (-1,1):
                            solid(A,ROOT+"/Land"+r+"/Rim"+s+str(j+1),
                                  1000*np.array(f[name])+[d*a,j*1.675,-.3],
                                  [2.6,.65,.6],white,slip,.04)
                        solid(A,ROOT+"/Stand"+r+"/Pad"+s,1000*np.array(f[name])+[d*(h-1.5),0,1.5],[3,9,3],white,pm)
                        for k in range(4):
                            u = [1,-1,0,0][k]
                            w = [0,0,1,-1][k]
                            A.box(p+"/Pad"+s+str(k),mm([d*a+u*1.91,w*1.91,.025]),mm([1.1,4.92,.05] if u else [2.72,1.1,.05]),gold,.00002)
                        A.box(p+"/Track"+s,mm([d*a,10,.022]),mm([.65,16,.044]),gold,.00001)
                        A.prism(p+"/Via"+s,mm([d*a,18,.04]),.0015,.00008,gold,20)
                        A.prism(p+"/Drill"+s,mm([d*a,18,.09]),.0007,.00005,ink,20)
                        for k in range(5):
                            x = d*(21+k*2.)
                            A.box(p+"/Edge"+s+str(k),mm([x,19.6,.03]),mm([1.3,6.8,.06]),gold,.00002)
                            A.box(p+"/Line"+s+str(k),mm([x,13-k,.02]),mm([.32,7+k*2,.04]),gold,.00001)
                    box("IC",[0,16,.75],[12,6,1.5],ink)
                    for j in range(6):
                        for d in (-1,1):
                            box("Pin"+str(2*j+(d+1)//2),[2*j-5,16+3.6*d,.28],[.7,1.5,.56],tin)
                mark(A,p,-26,-12,.05,r,ink if check else white)
    add_monitor(A,dark,white,gold,ink)
    return {"resistors":list(IDS)}


def rotation(q):
    w,x,y,z = q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def privileged_observation(env):
    objects = {}
    for key in PARTS:
        b = env.part_state(key)
        obj = {k: np.round(b[k],7).tolist() for k in ("pos","quat_wxyz")}
        f = env.spec["sites"][key[:2]]
        if len(key)==2:
            obj["size_m"] = [f["length"],.010,.010]
        else:
            l = spans(f)[int(key[3])]
            obj["size_m"] = [l,.0012,.0012]
            obj["end"] = (np.array(b["pos"])+rotation(b["quat_wxyz"])[:,0]*SIDES[key[2]]*l).tolist()
        objects[key] = obj
    return {"objects":objects,"fixtures":{"sites":env.spec["sites"],"worktop_z":BT,
            "stand_height":.003,"board_thickness":.0006,"gauge_slots":[.0026,.009]}}


def monitor(env, loads):
    # Warn on the current reading. Damage uses the same rolling 0.1 s
    # test as the offline judge. Keep the evidence even after a tool leaves.
    now = round(float(env.world.current_time),5)
    if not hasattr(env,"panel_state"):
        env.panel_state = {}
        env.load_history = []
    env.new_warnings = []
    env.load_history.append((now, loads, getattr(env,"load_pairs",{})))
    env.load_pairs = {}
    env.load_history = env.load_history[-3:]
    for key,limit in LIMITS.items():
        reading = loads.get(key,0.)
        warning = reading >= round(.55*limit,7)
        values = [v.get(key,0.) for _,v,_ in env.load_history]
        sustained = sorted(values)[1] if len(values)==3 else 0.
        overload = sustained > limit
        was_high,was_over,until,old = env.panel_state.get(key,(False,False,0.,None))
        for trigger,kind,window in ((warning and not was_high,"load_warning",1),
                                    (overload and not was_over,"load_damage",3)):
            if trigger:
                evidence = [dict(t=t,value=v[key],contacts=sorted(pairs.get(key,())))
                            for t,v,pairs in env.load_history[-window:] if v.get(key,0.)>0]
                env.event(kind, site=key, unit="N" if key.startswith("b") else "Nm",
                          value=reading if window==1 else sustained, samples=evidence)
        if warning and not was_high and old != "Red":
            site = ("land " if key.startswith("b") else "seal ") + key[-3:-1]
            env.new_warnings.append(site + (" west" if key.endswith("W") else " east"))
        if warning:
            until = now+2.
        color = "Red" if overload or old=="Red" else "Amber" if now<until else None
        if color!=old:
            for name in (old,color):
                if name:
                    lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(PANEL+"/"+key+name))
                    if name==color:
                        lamp.MakeVisible()
                    else:
                        lamp.MakeInvisible()
        env.panel_state[key] = warning,overload,until,color


def extra_state(env):
    """Return-map the elastic rotations to the yield surface every record tick.
    The angular force drive remains capped during all eight intervening substeps.
    The seal end has only elastic compliance, with a travel stop."""
    if not hasattr(env,"wire_rest"):
        env.wire_rest = {k:0. for k in PARTS if len(k)>2}
    angles = {}
    for r in IDS:
        case = rotation(env.part_state(r)["quat_wxyz"])
        for s in SIDES:
            last = case
            for i in range(4):
                key = r+s+str(i)
                R = rotation(env.part_state(key)["quat_wxyz"])
                a = math.degrees(math.atan2(-last[:,2]@R[:,0],last[:,0]@R[:,0]))
                angles[key] = round(a,4)
                if i:
                    rest = env.wire_rest[key]
                    da = a-rest
                    cap = yield_angle(env.spec,key)
                    if abs(da)>cap+.0001:
                        rest = a-math.copysign(cap,da)
                        env.wire_rest[key] = rest
                        prim = env.stage.GetPrimAtPath(bend_path(key))
                        UsdPhysics.DriveAPI(prim,"angular").GetTargetPositionAttr().Set(float(rest))
                last = R
    loads = getattr(env,"load",{})
    env.load = {}
    readings = {k:round(float(np.linalg.norm(v) if len(k)==3 else v),7) for k,v in loads.items()}
    monitor(env,readings)
    return {"angles":angles,"set_deg":dict(env.wire_rest),"loads":readings}


def on_contact_wants(n0,n1):
    return any(n in PARTS and len(n)==4 for n in (n0,n1))


def on_contact(env,n0,n1,points,friction=()):
    # The callback sorts the names but leaves the raw impulses in collider order.
    # Read the signed report once on steps with wire contact.
    k = env.world.current_time_step_index
    if getattr(env,"lead_step",None)==k:
        return
    env.lead_step = k
    from pxr import PhysicsSchemaTools
    pairs, pts, anchors = env.sim_if.get_full_contact_report()
    if not hasattr(env,"load"):
        env.load = {}
    load = env.load
    if not hasattr(env,"load_pairs"):
        env.load_pairs = {}
    roots = {}
    for h in pairs:
        if not h.num_contact_data:
            continue
        names = [env.name_of(str(PhysicsSchemaTools.intToSdfPath(c))) for c in (h.collider0,h.collider1)]
        for i,key in enumerate(names):
            if key not in PARTS or len(key)!=4:
                continue
            stem = key[:3]
            if stem not in roots:
                roots[stem] = np.array(env.part_state(stem+"0")["pos"])
            o = roots[stem]
            lever = load.setdefault(stem,np.zeros(3))
            other = names[1-i]
            pair = key+"|"+other
            for buf,start,count in ((pts,h.contact_data_offset,h.num_contact_data),
                                    (anchors,h.friction_anchors_offset,h.num_friction_anchors_data)):
                for j in range(start,start+count):
                    t = buf[j]
                    impulse = np.array(tuple(t.impulse))*((1-2*i)*30.)
                    if not impulse.any():
                        continue
                    env.load_pairs.setdefault(stem,set()).add(pair)
                    lever += np.cross(np.array(tuple(t.position))-o,impulse)
                    if other.startswith("land"):
                        # Accumulate by the ceramic hit, including two leads
                        # bearing on one land. The PCB and rails are separate.
                        rid = other[4:]
                        center = env.spec["sites"][rid]["board"][0]
                        label = "b"+rid+("W" if tuple(t.position)[0]<center else "E")
                    elif other.startswith("gauge"):
                        label = "g"+stem
                    else:
                        continue
                    if label.startswith("b"):
                        env.load_pairs.setdefault(label,set()).add(pair)
                    load[label] = load.get(label,0.)+float(impulse[2])

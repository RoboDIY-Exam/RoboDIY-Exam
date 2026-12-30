"""Service fixture for two-axis gravity balance of a binocular microscope head."""
import math
from collections import deque

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "balance-the-surgical-microscope"
TITLE = "Balance a surgical microscope"
GOAL = "Balance the microscope head at horizontal and 60 degrees, then secure it for transport."
LEVEL = "hard"
ROOT = S.ROOT
MECH = ROOT + "/Microscope"
JOINTS = MECH + "/Joints"
DECLARED_JOINTS = [JOINTS + "/"]
PARTS = {n: MECH + "/" + n for n in ("rotor", "saddle", "head", "screw_A", "screw_B", "pin", "brake")}
SEALABLE = dict.fromkeys(PARTS, False)
TOOL_NAMES = {"T00": "stock fingers"}
FAST_CONTACTS = True
FRICTION_ANCHORS = True
IK_SMOOTH = True
BIMANUAL = True
BT = BENCH_Z = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
MAIN_CAM = ((1.32, -.73, 1.50), (.37, .0, .98), 27.)
PIP_OFF = (-.245, .18, .165)
PIP_FOCAL = 43.
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
INTRO_LINE = "Two arms and two prints. Determine the camera adapter balance from gravity."
FOOTER = "Physical tilt bearing and slides · declared screw transmissions, brake and pin detents"
HANDLE = (-.101, .092, 0.)
SCREWS = {"A": (-.044, -.070, .046), "B": (.048, -.070, .046)}
PIN = (.009, -.115, 0.)
BRAKE = (.069, -.115, -.003)
TRAVEL = .014
PITCH = .012  # geared lead screw, slide advance per turn at the square
SHAFT_STOP_DEG = 360*.015/PITCH
DAMPING = .012  # N m s / degree
PIN_K = .72  # N m / degree of bronze bush deflection


# The captive pin passes through a spring guide ahead of its final bearing bore.
GUIDE_INDICES = (-6., -3., 3., 6.)
GUIDE_CLEARANCE_DEG = .65
GUIDE_FACE_MM = 11.5
LEVEL_CLEARANCE_DEG = .55
PILOT_CLEAR_MM = 12.9
EYE_PROOF_N = 6.
GUIDE_PROOF_N = 4.5
THRUST_PROOF_N = 6.
SLEEVE_PROOF_NM = .006
SLEEVE_WARNING_NM = .55 * SLEEVE_PROOF_NM
DRIVE_LAND = .0018
RELIEF = .00035


def make_spec(seed, variant=None):
    rng = np.random.default_rng(81000 + int(seed))
    p = [.46 + round(float(rng.uniform(-.012, .012)), 5),
         round(float(rng.uniform(-.012, .012)), 5), BT + .155]
    arms = {n: {"base": [0., s*.32, BT+.012], "station_key": k}
            for n, s, k in (("right", -1, "station"), ("left", 1, "station_left"))}
    stations = {v["station_key"]: {"center_xy": [-.05, .92 if n == "left" else -.92],
                "top_z": BT+.30, "opening": [.25, .15], "depth": .27} for n,v in arms.items()}
    return {"seed": int(seed), "task": TASK_ID, "robot_base": arms["right"]["base"],
            "arms": arms, **stations, "clear_top_z": p[2]+.16, "worktop_z": BT, "pivot": p,
            "eccentricity": [round(float(rng.choice([-1,1])*rng.uniform(.004,.010)), 6) for _ in range(2)],
            "guide_index_deg": float(rng.choice(GUIDE_INDICES)),
            "socket_clock_deg": {ax: float(rng.uniform(0., 90.)) for ax in SCREWS},
            "feed_hand": {ax: int(rng.choice((1, -1))) for ax in SCREWS},
            "floor_depth_m": {ax: float(rng.choice((.0055, .0076, .0032))) for ax in SCREWS},
            "hidden": ["floor_depth_m (floor beneath each recessed drive land)", "feed_hand (direction of each enclosed transmission)","eccentricity (camera adapter ballast in the tilt plane)",
                       "guide_index_deg (free position of the floating guide)"]}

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

def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))

def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 2 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]

def add_backdrop(A, spec):
    """Visual-only hospital workshop with a vinyl floor, wall cabinets, a cleaning supply shelf,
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
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf and two arm riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.22, .31, .34), .58, .24)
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
    return {"bench_xy": [x0, x1, y0, y1]}


def v3(p):
    return Gf.Vec3f(*map(float, p))


def rotation(angle):
    t = math.radians(angle)
    c, s = math.cos(t), math.sin(t)
    return np.array(((c, 0, s), (0, 1, 0), (-s, 0, c)))


def body(A, name, origin, mass, inertia, com=(0, 0, 0), yaw=0.):
    p = S._rigid(A, PARTS[name], origin, yaw, mass)
    m = UsdPhysics.MassAPI(p)
    m.CreateCenterOfMassAttr(v3(com))
    m.CreateDiagonalInertiaAttr(v3(inertia))


def joint(A, name, parent, child, offset, axis, limits, k, d, force):
    linear = axis in ("X-slide", "Z-slide", "Y-slide")
    cls = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
    j = cls.Define(A.stage, JOINTS + "/" + name)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([PARTS[child]])
    j.CreateAxisAttr(axis[0])
    j.CreateLocalPos0Attr(v3(offset))
    j.CreateLocalPos1Attr(v3((0,0,0)))
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear" if linear else "angular")
    drive.CreateTypeAttr("force")
    for fn, value in [(drive.CreateStiffnessAttr,k), (drive.CreateDampingAttr,d),
                      (drive.CreateMaxForceAttr,force), (drive.CreateTargetPositionAttr,0.),
                      (drive.CreateTargetVelocityAttr,0.)]:
        fn(float(value))
    return j


def add_task(A, spec):
    p = np.array(spec["pivot"])
    x, y, z = p
    root = UsdGeom.Xform.Define(A.stage, MECH).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    art = PhysxSchema.PhysxArticulationAPI.Apply(root)
    art.CreateEnabledSelfCollisionsAttr(False)
    art.CreateSleepThresholdAttr(0.)
    art.CreateSolverPositionIterationCountAttr(64)
    art.CreateSolverVelocityIterationCountAttr(8)
    base = MECH + "/Base"
    S._rigid(A, base, p, 0., 1.)
    fixed = UsdPhysics.FixedJoint.Define(A.stage, JOINTS + "/Mount")
    fixed.CreateBody1Rel().SetTargets([base])
    fixed.CreateLocalPos0Attr(v3(p))

    ivory = A.mat("Porcelain", (.83,.85,.80), .38,.08)
    slate = A.mat("YokeSlate", (.12,.22,.25), .40,.55)
    brass = A.mat("Brass", (.72,.48,.17), .27,.62)
    black = A.mat("Eyecup", (.035,.042,.049), .48)
    teal = A.mat("ScaleTeal", (.08,.59,.64), .40)
    orange = A.mat("IndexAmber", (.95,.41,.055), .40)
    glass = A.mat("CoatedGlass", (.08,.28,.45), .15,.65)
    pm = A.pmat("instrument", .28,.24)

    def box(path, c, sz, mat, coll=True):
        A.box(path, c, sz, mat, min(.0015,min(sz)/5))
        if coll:
            A.collider_box(path+"Col", c, sz, pm, .00015)

    def cyl(path,c,r,h,mat,axis="Z",coll=True):
        A.prism(path,c,r,h,mat,32,axis=axis)
        if coll:
            points = []
            for end in (-h/2,h/2):
                for i in range(20):
                    u,v = r*math.cos(i*math.pi/10),r*math.sin(i*math.pi/10)
                    off = (u,v,end) if axis == "Z" else ((u,end,v) if axis=="Y" else (end,u,v))
                    points.append(list(np.array(c)+off))
            prim = A.hull(path+"Col",points,None)
            A.make_collider(prim,pm,.00015)
            UsdGeom.Imageable(prim).MakeInvisible()

    box(base+"/Foot",(0,0,-.148),(.21,.28,.014),slate)
    for i, yy in enumerate((-.080,.053)):
        box(base+f"/Pillar{i}",(0,yy,-.072),(.041,.012,.143),ivory)
        cyl(base+f"/Bearing{i}",(0,yy,0),.024,.014,slate,"Y")
    # Engraved dial on the outside of the front cheek. Positive tilt lifts the nose.
    cyl(base+"/DialPlate",(0,-.087,0),.034,.004,slate,"Y")
    for i, deg in enumerate(range(-15, 81, 5)):
        loc = rotation(deg) @ [-.031,0,0] + [0,-.090,0]
        box(base+f"/DialTick{i}",loc,(.002,.001,.002) if deg not in (0,60) else (.005,.001,.003),
            teal if deg in (0,60) else brass,False)

    rotor, carriage, head = (PARTS[n] for n in ("rotor","saddle","head"))
    body(A,"rotor",p,.045,(.00025,.00035,.00025))
    joint(A,"Bearing",base,"rotor",(0,0,0),"Y",(-18,78),PIN_K,DAMPING,10.)
    cyl(rotor+"/Axle",(0,0,0),.009,.19,brass,"Y")
    cyl(rotor+"/PinBush",(.009,-.091,0),.0031,.0038,brass,"Y",False)
    cyl(rotor+"/BushMouth",(.009,-.093,0),.00165,.0003,black,"Y",False)
    box(rotor+"/Pointer",(-.016,-.092,0),(.032,.003,.002),orange)
    cyl(rotor+"/RestFollower",(-.053,-.063,0),.003,.009,brass,"Y")
    for i,deg in enumerate((-16.,76.)):
        padpos=rotation(deg)@[-.053,-.063,0.]
        box(base+f"/RestBracket{i}",(padpos[0],-.076,padpos[2]),(.009,.024,.012),slate)
        box(base+f"/Rest{i}",padpos,(.010,.009,.007),black)
    box(rotor+"/Bed",(0,0,-.034),(.14,.057,.010),slate)
    # Handling trunnion on the bearing carrier, unaffected by translation of the optics.
    hx,hy,hz = HANDLE
    box(rotor+"/Outrigger",(hx/2,.063,-.008),(.110,.010,.016),slate)
    box(rotor+"/JournalBoss",(hx,.070,-.004),(.012,.020,.015),slate)
    for i,dy in enumerate((-.012,0,.012)):
        box(rotor+f"/Cheek{i}",(hx,hy+dy,-.002),(.014,.006,.021),ivory)
    cyl(rotor+"/Trunnion",(hx,hy-.003,hz),.003,.036,brass,"Y")
    body(A,"saddle",p,.025,(.00006,.00008,.00006))
    joint(A,"SlideA",rotor,"saddle",(0,0,0),"X-slide",(-.015,.015),30000,260,120.)
    def dovetail(path,length,bottom,top,height,offset,vertical=False):
        pts=[]
        for u in (-length/2,length/2):
            for v,w in ((-bottom/2,0),(bottom/2,0),(-top/2,height),(top/2,height)):
                local=(w,v,u) if vertical else (u,v,w)
                pts.append((np.array(offset)+local).tolist())
        rail=A.hull(path,pts,brass)
        A.make_collider(rail,pm,.00015)
    dovetail(carriage+"/RailA",.122,.034,.046,.009,(0,0,-.030))
    dovetail(carriage+"/RailB",.041,.017,.024,.005,(.061,.009,-.002),True)
    # Two geared screw shafts sit on the carrier. Their small fixed static moments are
    # counterweighted by the casting. Only the eccentric adapter varies between jobs.
    eccentric = spec["eccentricity"]
    mass = .83
    screw_m = .010
    screw_moment = sum((np.array(t)*screw_m for t in SCREWS.values()),np.zeros(3))
    com = np.array([eccentric[0],0,eccentric[1]]) - screw_moment / mass
    body(A,"head",p,mass,(.0012,.0020,.0014),com)
    joint(A,"SlideB",carriage,"head",(0,0,0),"Z-slide",(-.015,.015),50000,220,150.)
    box(head+"/Housing",(0,.003,.002),(.125,.058,.047),ivory)
    cyl(head+"/Objective",(.037,.004,-.036),.023,.032,black)
    cyl(head+"/ObjectiveLens",(.037,.004,-.052),.018,.002,glass)
    for i,yy in enumerate((-.014,.020)):
        cyl(head+f"/Binocular{i}",(-.044,yy,.034),.012,.035,slate)
        cyl(head+f"/Eyecup{i}",(-.044,yy,.054),.014,.012,black)
        cyl(head+f"/EyeLens{i}",(-.044,yy,.061),.009,.002,glass)
    box(head+"/CameraAdapter",(.049,.005,.038),(.037,.049,.026),slate)
    box(head+"/CameraStripe",(.049,.005,.052),(.026,.035,.002),teal,False)
    glyphs={"A":("010","101","111","101","101"), "B":("110","101","110","101","110")}
    box(rotor+"/ScaleLandA",(0,.031,-.028),(.042,.002,.008),slate,False)
    box(carriage+"/ScaleLandB",(.0668,.013,0),(.0012,.009,.042),slate,False)
    for ax, loc in SCREWS.items():
        pos = np.array(loc)
        k = "screw_"+ax
        clock = spec["socket_clock_deg"][ax]
        body(A,k,p+pos,screw_m,(.000004,)*3,yaw=clock)
        shaft = joint(A,"Feed"+ax,rotor,k,pos,"Z",(-SHAFT_STOP_DEG,SHAFT_STOP_DEG),0.,18.,.009)
        half = math.radians(clock)/2
        shaft.CreateLocalRot0Attr(Gf.Quatf(math.cos(half),v3((0,0,math.sin(half)))))
        path = PARTS[k]
        depth = spec["floor_depth_m"][ax]
        # The loose-fitting entrance sleeve and the broached load-bearing land
        # have separate flats. A fully seated key clears the sleeve under torque.
        land_top = -depth + DRIVE_LAND
        for label, gap, width, bottom, top, mat in (
                ("Flange", .00565, .0032, -.00035, 0., brass),
                ("Sleeve", .00565, .00035, land_top + RELIEF, -.00035, brass),
                ("Land", .005, .0035, -depth, land_top, slate)):
            height = top-bottom
            for i,sign in enumerate((-1,1)):
                off = sign*(gap+width)/2
                box(path+f"/{label}X{i}",(off,0,(bottom+top)/2),(width,gap+2*width,height),mat)
                box(path+f"/{label}Y{i}",(0,off,(bottom+top)/2),(gap,width,height),mat)
        box(path+"/FlatWitness",(0,.0042,.00012),(.0049,.0009,.00023),ivory,False)
        box(path+"/Seat",(0,0,-depth-.001),(.012,.012,.002),black)
        box(rotor+"/GearcaseArm"+ax,(loc[0],-.048,.014),(.016,.055,.014),slate)
        box(rotor+"/Gearcase"+ax,pos+[0,0,-.020],(.024,.028,.025),slate)
        S.ring_colliders(A,rotor+"/Escutcheon"+ax,pos,.0091,.013,loc[2]-.008,loc[2]+.003,pm,n=16,visual_mat=ivory)
        # A peak indicator on the gearcase stays tripped for inspection. Its
        # load comes from the brass sleeve, independently of wrist lever arm.
        window = pos + [0, -.017, .001]
        box(rotor+"/Window"+ax,window,(.016,.009,.004),slate,False)
        flag = A.box(rotor+"/SleeveFlag"+ax,window+[0,0,.0021],(.013,.007,.001),orange)
        UsdGeom.Imageable(flag).MakeInvisible()
        for row,bits in enumerate(glyphs[ax]):
            for col,bit in enumerate(bits):
                if bit=="1":
                    box(rotor+f"/Letter{ax}{row}{col}",pos+[(col-1)*.0012,-.0108,(2-row)*.0012-.013],
                        (.0012,.002,.0012),ivory,False)
        for i in range(7):
            j = i-3
            delta = [j*.005,.0323,-.028] if ax=="A" else [.0678,.013,j*.005]
            box((rotor if ax=="A" else carriage)+"/Scale"+ax+str(i),delta,(.001,.002,.003) if ax=="A" else (.002,.003,.001),brass,False)
    box(carriage+"/IndexA",(0,.032,-.026),(.001,.002,.006),teal,False)
    box(head+"/IndexB",(.0683,.017,0),(.002,.005,.001),teal,False)

    box(base+"/ControlRail",(.038,-.094,-.024),(.096,.025,.010),slate)
    for name, loc in (("pin",PIN),("brake",BRAKE)):
        path = PARTS[name]
        body(A,name,p+loc,.035,(.000004,)*3)
        joint(A,name,base,name,loc,"Y-slide",(-TRAVEL,0.),0.,1000.,2.)
        # The eye has two crossbars, separated along the draw direction.
        # A roof covers the bars; there is access through the narrow side mouth.
        for i,yy in enumerate((-.005,.005)):
            box(path+f"/Bar{i}",(.002,yy,0),(.011,.003,.005),brass if name=="pin" else teal)
        box(path+"/Spine",(.008,0,0),(.003,.013,.005),brass)
        if name=="brake":
            box(path+"/Shoe",(-.033,.028,.002),(.067,.006,.011),slate)
            box(path+"/Pad",(-.061,.029,.002),(.012,.007,.016),black)
        cyl(path+"/Rod",(.0,.019,0),.0015,.032,brass,"Y")
        q=np.array(loc)
        box(base+"/Bracket"+name,q+[.013,.012,-.016],(.009,.03,.023),slate)
        box(base+"/Hood"+name,q+[.006,-.006,.005],(.019,.035,.003),ivory)
        box(base+"/Guard"+name,q+[.016,-.006,-.004],(.003,.035,.023),slate)
        box(base+"/Witness"+name,q+[.017,-TRAVEL,.007],(.005,.001,.002),teal,False)
    # Fine service graduations on a second track. The hidden spring lives under
    # the front hood. The visible bands on the rod witness axial travel.
    cyl(base+"/DialRim",(0,-.087,0),.042,.0035,slate,"Y",False)
    for i, deg in enumerate(GUIDE_INDICES):
        loc = rotation(deg) @ [-.039,0,0] + [0,-.090,0]
        box(base+f"/GuideTick{i}",loc,(.004,.001,.00065),brass,False)
    box(PARTS["pin"]+"/DrawLeaf",(.005,.008,0),(.003,.0005,.004),brass,False)
    for i, yy in enumerate((.0205,.0235)):
        cyl(PARTS["pin"]+f"/PilotBand{i}",(0,yy,0),.00156,.001,teal,"Y",False)
    return {"pivot": spec["pivot"], "bearing":JOINTS+"/Bearing"}


def post_build(H,spec):
    from robodiy_sim import bimanual
    return bimanual.add_second_arm(H,spec,None)


def name_of(p):
    if "/Bench/" in p:
        return "bench"
    if "/Base/" in p:
        return "stand"
    return None


def tilt(env):
    w,x,y,z = env.part_state("rotor")["quat_wxyz"]
    return math.degrees(math.atan2(2*(w*y-x*z),1-2*(y*y+x*x)))


def geometry(env):
    angle = tilt(env)
    R = rotation(angle)
    p = np.array(env.spec["pivot"])
    values = {"tilt_deg":angle}
    for name,origin in (("pin",PIN),("brake",BRAKE)):
        values[name+"_mm"] = 1000*(p[1]+origin[1]-env.part_state(name)["pos"][1])
    for ax,loc in SCREWS.items():
        w,x,y,z = env.part_state("screw_"+ax)["quat_wxyz"]
        screw_x = [1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)]
        local = R.T @ screw_x
        values["yaw_"+ax] = math.degrees(math.atan2(local[1],local[0]))
    da = R.T @ (np.array(env.part_state("saddle")["pos"])-p)
    db = R.T @ (np.array(env.part_state("head")["pos"])-np.array(env.part_state("saddle")["pos"]))
    values.update(A_mm=da[0]*1000,B_mm=db[2]*1000)
    return values


def on_contact_wants(a,b):
    return any(n in ("rotor","screw_A","screw_B") for n in (a,b)) and any(n.startswith(("tool:","robot:")) for n in (a,b))


def on_contact(env,a,b,points,friction=()):
    s = getattr(env,"_service",None)
    if s is None: return
    if "rotor" in (a,b):
        center=s["handle"]
        for pt,imp in points:
            d=np.array(pt)-center
            # Only the journal inside the two slots carries a handling load.
            # The outer faces of the cheek guards are not handling surfaces.
            in_slot=abs(abs(d[1])-.006)<.0029
            if in_slot and np.hypot(d[0],d[2]) < .0042:
                s["support_impulse"]+=float(np.linalg.norm(imp))
    else:
        for ax in "AB":
            if "screw_"+ax in (a,b):
                axis = s["axis"]
                center = s["center_"+ax]
                for contacts in (points,friction):
                    for pt,imp in contacts:
                        arm = np.array(pt)-center
                        moment = float(axis @ np.cross(arm,imp))
                        s["imp_"+ax] += moment
                        if axis @ arm > DRIVE_LAND + RELIEF/2 - env.spec["floor_depth_m"][ax]:
                            s["sleeve_imp_"+ax] += moment


# Four consecutive 30 Hz readings span 0.1 s from the first to the last.
# Zero-filled histories also protect the start of an episode.
def load_history():
    return deque([0.] * 4, maxlen=4)


def sustained(history, value):
    history.append(value)
    return min(history)


class SleeveStop(Exception):
    pass


def install_sleeve_guard(env, service):
    """Wire the fixture's moment switch into guarded TCP moves in this cell."""
    move_tcp = env.move_tcp

    def move(tcp_xyz, yaw_deg=0., tilt_deg=0., speed=.10, settle=.25, servo=True, stop_force=None):
        args = (tcp_xyz, yaw_deg, tilt_deg, speed, settle, servo)
        if stop_force is None:
            return move_tcp(*args)

        # Keep a short, measured approach history for the physical back-off.
        # The amber window latches. The switch rearms whenever its load falls.
        step = env.step
        clear_positions = deque(maxlen=3)
        previous_trip = service["switch_trip"]

        def watch(n=1):
            while n > 0:
                k = min(n, 8 - int(env.world.current_time_step_index) % 8)
                clear_positions.append(env.robot.get_joint_positions()[:7].copy())
                step(k)
                n -= k
                if service["switch_trip"] != previous_trip:
                    raise SleeveStop

        env.step = watch
        try:
            return move_tcp(*args, stop_force=stop_force)
        except SleeveStop:
            pass
        finally:
            env.step = step

        _, axis, torque = service["switch_trip"]
        force = float(np.linalg.norm(env.wrist_wrench()[0]))
        env.cmd_vel[:] = 0.
        env.cmd[:7] = clear_positions[0]
        env.hold(.25)
        env.sync_yaw()
        remaining = float(np.linalg.norm(np.asarray(tcp_xyz) - env.tcp())) * 1000
        env.event("guarded_stop", stopped_by="sleeve_warning", axis=axis,
                  torque_Nm=round(torque, 6), force_N=round(force, 2), remaining_mm=round(remaining, 2))
        return {"reached": False, "stopped_on_contact": True, "stopped_by": "sleeve_warning",
                "axis": axis,
                "contact_force_N": round(force, 2), "remaining_mm": round(remaining, 2)}

    env.move_tcp = move


def extra_state(env):
    g=geometry(env)
    s=getattr(env,"_service",None)
    if s is None:
        s=env._service={"last_t":-1,"open_pin":False,"open_brake":False,"loose":False,"scored":False,
                        "pin_loads":{k:load_history() for k in ("pull","side","press")},"seated":True,"pin_limit":0.,
                        "guide_sprung":False,"eye_yielded":False,"guide_bent":False,"support_impulse":0.,
                        "angle_A":0.,"angle_B":0.,"imp_A":0.,"imp_B":0.,"yaw_A":g["yaw_A"],"yaw_B":g["yaw_B"],
                        "thrust":{ax:load_history() for ax in SCREWS},"set_rings":set(),
                        "sleeve_imp_A":0., "sleeve_imp_B":0., "torn_sleeves":set(), "sleeve_warned":set(),
                        "sleeve_torque":{ax:load_history() for ax in SCREWS},
                        "switch_high":set(), "switch_trip":None,
                        "end_torques":{ax:load_history() for ax in SCREWS},
                        "stripped":set(),"cache":{},"drives":{}}
        install_sleeve_guard(env,s)
    t=env.world.current_time
    if s["last_t"]==t: return s["record"]
    s["last_t"]=t
    def set_drive(j, prop, val):
        if s["cache"].get((j,prop)) == val: return
        if j not in s["drives"]:
            kind="angular" if j=="Bearing" else "linear"
            s["drives"][j]=UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(JOINTS+"/"+j),kind)
        getattr(s["drives"][j],"Get"+prop+"Attr")().Set(float(val))
        s["cache"][j,prop]=val
    rot=rotation(g["tilt_deg"])
    p=np.array(env.spec["pivot"])
    s["handle"]=p+rot@HANDLE
    s["axis"]=rot[:,2]
    stopped=0.
    for ax,loc in SCREWS.items():
        s["center_"+ax]=p+rot@loc
        k="yaw_"+ax
        s["angle_"+ax]+=(g[k]-s[k]+180)%360-180
        s[k]=g[k]
        # Net tool load into the shaft is carried by the three spring thrust tabs.
        # The recorder's vector acts on the alphabetically first member of each pair.
        screw = "screw_"+ax
        thrust = 0.
        for pair, reading in env.contact_tick.items():
            first, second = pair.split("|")
            if first == screw and second.startswith(("tool:", "robot:")):
                thrust += max(0., -float(s["axis"] @ reading["net"])/8)
            elif second == screw and first.startswith(("tool:", "robot:")):
                thrust += max(0., float(s["axis"] @ reading["net"])/8)
        g["thrust_"+ax+"_N"] = thrust
        load = sustained(s["thrust"][ax], thrust)
        if load > THRUST_PROOF_N and ax not in s["set_rings"]:
            s["set_rings"].add(ax)
            env.event("thrust_ring_set",axis=ax,thrust_N=round(load,3))
        torque = abs(s["sleeve_imp_"+ax])*30
        s["sleeve_imp_"+ax] = 0.
        g["sleeve_"+ax+"_Nm"] = torque
        sleeve_load = sustained(s["sleeve_torque"][ax], torque)
        if torque >= SLEEVE_WARNING_NM:
            if ax not in s["switch_high"]:
                s["switch_trip"] = (t, ax, torque)
                s["switch_high"].add(ax)
        else:
            s["switch_high"].discard(ax)
        if torque >= SLEEVE_WARNING_NM and ax not in s["sleeve_warned"]:
            s["sleeve_warned"].add(ax)
            flag = env.stage.GetPrimAtPath(PARTS["rotor"]+"/SleeveFlag"+ax)
            UsdGeom.Imageable(flag).MakeVisible()
            env.event("sleeve_warning",axis=ax,torque_Nm=round(torque,6))
        if ax not in s["torn_sleeves"] and sleeve_load > SLEEVE_PROOF_NM:
            s["torn_sleeves"].add(ax)
            env.event("sleeve_tongue_torn",axis=ax,torque_Nm=round(sleeve_load,6))
        q=float(np.clip(env.spec["feed_hand"][ax]*PITCH*s["angle_"+ax]/360,-.015,.015))
        if ax not in s["stripped"] and ax not in s["set_rings"] and ax not in s["torn_sleeves"]:
            set_drive("Slide"+ax,"TargetPosition",round(q,7))
            # Use the joint's own end of travel. The slide can lag its target
            # under load; a shaft still approaching the stop is free to turn.
            at_stop = abs(s["angle_"+ax]) >= SHAFT_STOP_DEG - .001
            torque = abs(s["imp_"+ax])*30 if at_stop else 0.
            stop_load = sustained(s["end_torques"][ax], torque)
            stopped = max(stopped,stop_load)
            if stop_load>.32:
                s["stripped"].add(ax)
                shaft=UsdPhysics.RevoluteJoint.Get(env.stage,JOINTS+"/Feed"+ax)
                shaft.GetLowerLimitAttr().Set(-1.e6)
                shaft.GetUpperLimitAttr().Set(1.e6)
                env.event("stripped_feed_nut",axis=ax,torque_Nm=round(stop_load,3))
        s["imp_"+ax]=0.
    for name in ("pin","brake"):
        dist=g[name+"_mm"]
        if dist>8: s["open_"+name]=True
        if dist<6: s["open_"+name]=False
    # A pin cannot seat through the solid face of a misaligned yoke.
    angle = g["tilt_deg"]
    if g["pin_mm"]>=7.5: s["seated"]=False
    if g["pin_mm"]<7. and abs(angle)<=LEVEL_CLEARANCE_DEG: s["seated"]=True
    seated=s["seated"]
    blocked=not seated and abs(angle)>LEVEL_CLEARANCE_DEG
    # On withdrawal the shaft carries the spring guide until its tip clears.
    # The unloaded guide then springs to an internal assembly-dependent position.
    # Once the pilot passes through, it carries the guide back to horizontal.
    if g["pin_mm"] >= PILOT_CLEAR_MM:
        s["guide_sprung"] = True
    aligned = abs(angle - env.spec["guide_index_deg"]) <= GUIDE_CLEARANCE_DEG
    if s["guide_sprung"] and aligned and g["pin_mm"] < GUIDE_FACE_MM - .5 and not s["guide_bent"]:
        s["guide_sprung"] = False
    against_guide = (s["pin_limit"] == -GUIDE_FACE_MM/1000 and
                     abs(g["pin_mm"]-GUIDE_FACE_MM) < .25)
    guide_blocked = s["guide_bent"] or (s["guide_sprung"] and not aligned)
    limit = -GUIDE_FACE_MM/1000 if guide_blocked else (-.0072 if blocked else 0.)
    if limit != s["pin_limit"]:
        UsdPhysics.PrismaticJoint.Get(env.stage,JOINTS+"/pin").GetUpperLimitAttr().Set(limit)
        s["pin_limit"] = limit
    side = abs(PIN_K*g["tilt_deg"])/.009 if seated else 0.
    # Light over-centre detents and the friction of a side-loaded groove.
    # Cap the drive at the detent/bush load so real tool contact must move each slide.
    for name in ("pin","brake"):
        target = -TRAVEL if s["open_"+name] else 0.
        if name=="pin" and blocked:
            target=-TRAVEL
        set_drive(name,"TargetPosition",target)
        in_groove=name=="pin" and seated and side>7.5 and g["pin_mm"]<1.8
        set_drive(name,"Stiffness",30000. if in_groove else 850.)
        set_drive(name,"Damping",1000. if name=="pin" and seated and side>4. else 65.)
        groove=1.7 if in_groove else .82
        set_drive(name,"MaxForce",round(.65+(groove*side if name=="pin" else 0.),2))
    rest=float(np.clip(angle,-16.,76.))
    on_rest=not seated and angle!=rest
    set_drive("Bearing","TargetPosition",rest if on_rest else 0.)
    set_drive("Bearing","Stiffness",PIN_K if seated else (.09 if on_rest else 0.))
    set_drive("Bearing","Damping",DAMPING if s["open_brake"] or seated else 1.)
    set_drive("Bearing","MaxForce",10. if seated or s["open_brake"] else .15)
    # The recorder stores the net push on the alphabetically first body, summed over
    # eight steps. The outward component on the pin points toward negative world y.
    # Each pair contributes its net axial push, averaged over the eight physics
    # steps in this record tick. Add jaw contributions in the loading direction.
    axial = [v["net"][1]/8 for k,v in env.contact_tick.items()
             if k.startswith(("pin|tool:", "pin|robot:"))]
    pull = sum(max(0., -f) for f in axial)
    face_push = sum(max(0., f) for f in axial) if against_guide else 0.
    sup=s["support_impulse"]*30
    s["support_impulse"]=0.
    a = sustained(s["pin_loads"]["pull"], pull)
    b = sustained(s["pin_loads"]["side"], side)
    press = sustained(s["pin_loads"]["press"], face_push)
    if a>13 and b>8 and not s["scored"]:
        s["scored"] = True
        env.event("bush_scored",pull_N=round(pull,5),side_N=round(side,5))
    if a > EYE_PROOF_N and not s["eye_yielded"]:
        s["eye_yielded"] = True
        env.event("draw_eye_yielded", pull_N=round(a,3))
    if press > GUIDE_PROOF_N and not s["guide_bent"]:
        s["guide_bent"] = True
        env.event("pilot_guide_bent", push_N=round(press,3))
    s["loose"] |= stopped>.32
    g.update(guide_sprung=s["guide_sprung"],sleeve_torn=bool(s["torn_sleeves"]),pin_axial_N=pull,bush_side_N=side,stop_torque_Nm=stopped,bush_scored=s["scored"],
             thrust_ring_set=bool(s["set_rings"]),nut_stripped=s["loose"],support_N=sup,guide_face_push_N=face_push,
             eye_yielded=s["eye_yielded"],guide_bent=s["guide_bent"])
    s["record"]={k:round(float(v),5) if not isinstance(v,bool) else v for k,v in g.items()}
    return s["record"]


def privileged_observation(env):
    g=geometry(env)
    p=np.array(env.spec["pivot"])
    R=rotation(g["tilt_deg"])
    objs={name: {k:v for k,v in env.part_state(name).items() if k in ("pos","quat_wxyz")} for name in PARTS}
    return {"objects":objs,"fixtures":{"pivot_xyz":p.tolist(),"trunnion_xyz":(p+R@HANDLE).tolist(),
            "trunnion_radius_m":.003,"slot_spacing_m":.012,"slot_width_m":.006,"square_well_m":.005,
            "screw_lead_m":PITCH,"scales":g,"detent_stroke_m":TRAVEL,
            "pin_eye_note":"origin halfway between bars spaced 10 mm along y; hood open toward -x",
            "brake_note":"same guarded stroke as adjacent pin, draw toward -y to open"}}


def CAMERAS(spec):
    return {"overview":MAIN_CAM,"dial":((.44,-.50,1.055),(.46,-.04,.956),55.),
            "slides":((.63,-.25,1.32),(.46,0,.962),47.),
            "handling":((.37,.36,1.14),(.39,.08,.984),52.)}

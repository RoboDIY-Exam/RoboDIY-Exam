"""A side-hung pet door on a service stand. Geometry local to the hinge is in mm."""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "adjust-the-door-closer"
TITLE = "Adjust a door closer"
GOAL = "Adjust the pet door’s sweep and latch speeds, then prove that it catches."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .80
COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1 = -.34, 1.08, -.45, .78
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((.96, .84, 1.52), (.43, -.03, .91), 32.)
PIP_OFF = (.10, -.10, .19)
PIP_FOCAL = 42.
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
IK_SMOOTH = FAST_CONTACTS = True
M = ROOT + "/Closer"
F = ROOT + "/Frame"
VALVES = ("a", "b")
RELEASE_DEG = 85
MARK_ALLOWANCE_DEG = .25
RING_DEPTH_DEG = 540 - 85
PARTS = {k: M + "/" + k for k in ("leaf", "ear", "tongue")}
PARTS["seal"] = ROOT + "/Seal"
PARTS.update({k: ROOT + "/Needle_" + k + "/Head" for k in VALVES})
DECLARED_JOINTS = [M + "/", ROOT + "/SealTravel", ROOT + "/Needle_"]
SEALABLE = dict.fromkeys(PARTS, False)
FOOTER = "Declared spring closer, metering valves, sprung ear, seal and latch"
INTRO_LINE = "Two unmarked valves and a service timer"

def make_spec(seed, variant=None):
    r = np.random.default_rng(int(seed))
    x, y = round(r.uniform(.350,.376),5), round(r.uniform(-.083,-.057),5)
    # Each starting pair has one restricted and one open circuit.
    sweep = int(r.integers(2))
    settings = [r.uniform(70,148), r.uniform(414,527)]
    r.shuffle(settings)
    torque = r.uniform(.277,.313)
    preload = 3.48*torque+r.uniform(-.03,.03)
    slots = r.uniform(-65,65,2).tolist()
    pin_x = round(r.uniform(132,162),2)
    pin_z = round(r.uniform(103,117),2)
    shoe = round(r.uniform(171,185),2)
    # The formed backing strip bears on a different land when the slide extends.
    # Draw a working height on the ear at least 4.5 mm from its pilot height.
    lower = max(0., pin_z-4.5-103)
    upper = max(0., 117-pin_z-4.5)
    pick = r.uniform(0., lower+upper)
    working_z = 103+pick if pick < lower else pin_z+4.5+(pick-lower)
    return dict(seed=int(seed), task=TASK_ID, units="m", worktop_z=BT, robot_base=[0,0,BT+.012],
                clear_top_z=.975, hinge=[x,y,BT], sweep=sweep, settings=settings,
                spring=torque, preload=preload, slots=slots,
                heads=[[x+dx,y-.062,BT+.134] for dx in (.019,.053)],
                station=dict(center_xy=[-.02,-.60], top_z=1.12, opening=[.25,.15], depth=.27),
                rivet_mm=pin_x, rivet_z_mm=pin_z, working_z_mm=round(working_z,2),
                shoe_mm=shoe, pin_limit_Nmm=round(1.9*r.uniform(.7,1.3),4),
                diaphragm_limit_kPa=round(50*r.uniform(.7,1.3),4),
                hidden=["shoe_mm", "spring", "preload", "settings", "sweep", "rivet_mm",
                        "rivet_z_mm", "working_z_mm", "pin_limit_Nmm", "diaphragm_limit_kPa"])


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------- the kitchen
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
    A.prism(P + "/Kettle", (0.62, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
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
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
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
def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))




# ------------------------------------------------------------------------------------------------ runtime hooks
def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 2 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]



def CAMERAS(spec):
    return {"overview": MAIN_CAM,
            "arc": ((.456,.001,1.52),(.456,0,.8),31.),
            "valves": ((.399,-.15,1.13),(.399,-.133,.933),43.),
            "release": ((.528,-.025,1.09),(.532,-.07,.91),42.),
            "strike": ((.702,-.054,.897),(.563,-.067,.889),42.),
            "timer": ((.526,-.435,1.09),(.526,-.20,.856),41.)}

def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()

def name_of(p):
    if any("/Frame/"+n in p for n in ("Base","Timer","Glass")): return "stand"
    if "/Frame/" in p: return "frame"
    if "/Bench/" in p: return "counter"
    if "/Ground" in p: return "floor"

def mm(v):
    return tuple(float(x)*.001 for x in v)

def box(A, path, pos, size, mat, pm=None, bevel=.45):
    A.box(path, mm(pos), mm(size), mat, .001*bevel)
    if pm:
        A.collider_box(path+"Col", mm(pos), mm(size), pm, .00025)

def base(A, path, xyz):
    # A fixed-base articulation expresses a drive ceiling in Nm instead of impulse.
    root = UsdGeom.Xform.Define(A.stage, path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root)
    pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64)
    pa.CreateSolverVelocityIterationCountAttr(4)
    b = path + "/Base"
    bp = A.xform(b, xyz).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(bp)
    mb = UsdPhysics.MassAPI.Apply(bp)
    mb.CreateMassAttr(.5)
    mb.CreateDiagonalInertiaAttr(Gf.Vec3f(.0001,.0001,.0001))
    j = UsdPhysics.FixedJoint.Define(A.stage, path+"/Ground")
    j.CreateBody1Rel().SetTargets([b])
    j.CreateLocalPos0Attr(Gf.Vec3f(*xyz))
    return b

def bearing(A, path, parent, child, axis, limits, k, target, damping, cap, anchor=(0,0,0), yaw=0., linear=False):
    kind = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
    j = kind.Define(A.stage, path)
    if parent: j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateAxisAttr(axis)
    j.CreateLocalPos0Attr(Gf.Vec3f(*anchor))
    a = math.radians(yaw/2)
    j.CreateLocalRot0Attr(Gf.Quatf(math.cos(a),0,0,math.sin(a)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    j.CreateLocalRot1Attr(Gf.Quatf(1,0,0,0))
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear" if linear else "angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(float(k))
    d.CreateTargetPositionAttr(float(target))
    d.CreateDampingAttr(float(damping))
    d.CreateMaxForceAttr(float(cap))
    d.CreateTargetVelocityAttr(0.)
    return PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())

def door(A, sp, c, pm):
    h = sp["hinge"]
    b = base(A,M,h)
    p, e, t = [PARTS[k] for k in ("leaf","ear","tongue")]
    S.rigid(A,p,h,0,.56)
    box(A,p+"/Panel",(96,0,55),(178,8,86),c["blue"],pm,2)
    box(A,p+"/Stile",(186,0,55),(6,12,86),c["navy"],pm)
    box(A,p+"/Shoe",(108,0,16),(204,12,9),c["navy"],pm)
    for i in (-1,1):
        box(A,p+f"/Inset{i+1}",(96,4*i,56),(147,.4,57),c["teal"])
        for n in range(4):
            box(A,p+f"/Slot{i+1}x{n}",(82+10*n,4.3*i,55),(4,.4,36),c["blue"])
    box(A,p+"/Top",(94,0,94),(181,14,8),c["navy"],pm)
    box(A,p+"/Lip",(147,-4,106),(37,4,16),c["teal"],pm)
    A.make_collider(A.prism(p+"/Spindle",(0,0,.0615),.011,.105,c["gold"]),pm,.0003)
    bearing(A,M+"/Hinge",b,p,"Z",(0,107),0,0,.018,.375)
    # The slim pull has spring travel. It cannot lift the bolt.
    S.rigid(A,e,h,0,.032)
    box(A,e+"/Pull",(147,7,109),(38,4,22),c["orange"],pm)
    box(A,e+"/Foot",(147,3,97),(38,12,3),c["orange"],pm)
    bearing(A,M+"/Flex",p,e,"Y",(0,.009),1000,0,6,30,linear=True)
    S.rigid(A,t,h,0,.019)
    box(A,t+"/Lift",(184.5,0,107),(33,15,4),c["cream"],pm)
    box(A,t+"/Bolt",(201,0,94),(9,2.2,23),c["cream"],pm)
    box(A,t+"/Guide",(193,0,99),(7,8,16),c["gold"],pm)
    bearing(A,M+"/Return",p,t,"Z",(0,.00505),85,-sp["preload"]/85,1.35,15,linear=True)
    # White tip bottoms at 82.5. Its trailing face clears the keeper with 0.65 mm play.
    points = [(x,y,z) for x in (195,210) for y,z in ((1.75,73),(1.75,86.1),(2.2,86.1),(5.9,82),(5.9,73))]
    A.make_collider(A.hull(F+"/Strike",[mm(q) for q in points],c["gold"]),pm,.00012)
    box(A,F+"/Pedestal",(220,4,41),(13,12,69),c["navy"],pm)
    box(A,F+"/Keeper",(209,4,70),(28,6,6),c["gold"],pm)
    for side in (-1,1):
        box(A,p+f"/Sleeve{side+1}",(191,5.4*side,93),(10,2,10),c["navy"],pm)
    A.prism(p+"/Bearing",(0,0,.1158),.007,.004,c["silver"])
    A.prism(F+"/Bush",(0,0,.008),.012,.004,c["silver"])
    # The draught strip has a spring-backed pad with 2 mm compression at closure.
    a = [h[0]+.171,h[1]-.009,h[2]+.064]
    S.rigid(A,PARTS["seal"],a,0,.024)
    box(A,PARTS["seal"]+"/Rubber",(0,0,0),(14,10,21),c["rubber"],pm)
    bearing(A,ROOT+"/SealTravel",None,PARTS["seal"],"Y",(-.003,.002),160,.002,1.,10,anchor=a,linear=True)
    box(A,F+"/Jamb",(171,-24,52),(24,12,89),c["navy"],pm)
    box(A,F+"/Strip",(171,-17,56),(19,2,70),c["rubber"],pm)

def add_task(A,sp):
    h = sp["hinge"]
    A.xform(F,h)
    cols = dict(navy=(.028,.068,.088),blue=(.06,.31,.39),teal=(.16,.52,.54),cream=(.97,.94,.82),
                orange=(1.,.27,.045),gold=(.88,.52,.12),rubber=(.038,.042,.046),silver=(.52,.58,.59))
    c = {n:A.mat(n,rgb,.33,.63 if n in ("gold","silver") else .08) for n,rgb in cols.items()}
    pm = A.pmat("glide",.03,.02,"min")
    box(A,F+"/Base",(84,12,3),(320,470,6),c["navy"],pm,2)
    box(A,F+"/Mat",(84,12,6),(307,457,1),c["cream"])
    for i,x in enumerate((-58,226)):
        for j,y in enumerate((-199,224)):
            A.prism(F+f"/Bolt{i}{j}",mm((x,y,6.8)),.0045,.0007,c["silver"],24)
            box(A,F+f"/Cut{i}{j}",(x,y,7.2),(6,.95,.1),c["navy"])
    arc = [mm((215*math.cos(v),215*math.sin(v),6.75)) for v in np.linspace(0,math.radians(105),96)]
    A.curve(F+"/Scale",arc,.0009,c["navy"])
    for deg in range(0,106,5):
        th = math.radians(deg)
        g = F+f"/Tick{deg}"
        A.xform(g,(0,0,0),deg)
        long = deg in (0,15,80,85)
        box(A,g+"/Mark",(208 if long else 218,0,6.7),(32 if long else 10,2 if long else .9,.25),
            c["orange" if deg==85 else "navy"])
    door(A,sp,c,pm)
    c["white"]=A.mat("SeatWhite",(.98,.98,.98),.3,0,emissive=(2.,2.,2.))
    valves(A,sp,c,pm)
    display(A,c,pm)
    box(A,PARTS["tongue"]+"/Stripe",(184.5,0,109.2),(29,4,.4),A.mat("Warn",(1.,.86,0),.3,0,emissive=(2.,1.4,.0)))
    show(A.stage,PARTS["tongue"]+"/Stripe",False)
    # Strain and travel indicators on the lower bezel, visible from the timer camera.
    for name,x,rgb in (("In",140,(1.,.42,0.)), ("Centre",162,(.05,1.,.16)),
                       ("Out",184,(1.,.42,0.)), ("Over",205,(1.,.04,.02)),
                       ("Clear",117,(.18,.55,1.)), ("Side",107,(1.,.84,.04)),
                       ("Lower",151,(.74,.13,1.)), ("Higher",173,(.74,.13,1.)),
                       ("HeelIn",130,(.04,.92,1.)), ("HeelOut",195,(.04,.92,1.)),
                       ("Balanced",162,(.04,.92,1.)), ("Pressure",216,(1.,.05,.39)),
                       ("Working",144,(1.,1.,1.)), ("PinStrain",195,(1.,.04,.02))):
        led=A.mat("Gauge"+name,rgb,.3,0,emissive=tuple(2*v for v in rgb))
        box(A,F+"/Lamp"+name,(x,-105 if name.startswith("Heel") or name in ("Balanced","Working") else -159,55.9),(8,5,.6),led)
        show(A.stage,F+"/Lamp"+name,False)
    return {"hinge": h}

def yaw(st):
    w,x,y,z=st["quat_wxyz"]
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def extra_state(env):
    sp=env.spec
    angle=yaw(env.part_state("leaf"))
    lift=(env.part_state("tongue")["pos"][2]-BT)*1000
    weight=max(0.,min(1.,(angle-12)/8))
    ds,dl=needles(env)
    coeff=weight*ds+(1-weight)*dl
    # The cam uncovers a final bleed port. A deeply seated needle masks it.
    if angle < 3.8:
        coeff = min(coeff, .078 + 3.8*max(0.,coeff-1.26)**2)
    d=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(M+"/Hinge"),"angular")
    d.GetDampingAttr().Set(float(math.radians(coeff)))
    d.GetTargetVelocityAttr().Set(float(-math.degrees((sp["spring"]+.00035*angle)/coeff)))
    return gauges(env,angle,lift)

def privileged_observation(env):
    sp=env.spec
    objs={k:{"pos":s["pos"],"quat_wxyz":s["quat_wxyz"]} for k in PARTS for s in [env.part_state(k)]}
    objs["leaf"].update(angle_deg=round(yaw(objs["leaf"]),4),span_m=.21,top_m=.898)
    objs["ear"].update(inner_face_mm={"x":[128,166],"y":5,"z":[98,120]},travel_m=.009)
    objs["tongue"].update(tab_mm={"x":[168,201],"y":[-7.5,7.5],"z":[105,109]},
                           lift_mm=round(1000*(objs["tongue"]["pos"][2]-BT),3),travel_m=.00505)
    for i,k in enumerate(VALVES):
        objs[k].update(top_xyz=sp["heads"][i],slot_deg=round(yaw(objs[k])%180,3),
                       slot_width_m=.0027,slot_depth_m=.0033,head_radius_m=.0041,
                       white_ring=env._deg[i]>=RING_DEPTH_DEG)
    return {"objects":objs,"fixtures":{
        "hinge":sp["hinge"],"ear_channel_mm":{"x":[129,165.5],"y":[-2,5],"floor_z":98.5},
        "note":"mm relative to hinge with door closed and both slides relaxed. +y out, +z up.",
        "strike_mm":{"x":[195,210],"y":[1.75,5.9],"crest_z":86.1,"tip_rest_z":82.5},
        "boss_m":{"bore_diameter":.0092*math.cos(math.pi/16),"outside_diameter":.0152,"rise":.009},
        "lamps":sorted(env._lamps),"timer_s":list(env._times),"yellow_stripe":env._stripe,"worktop_z":BT}}

def valves(A, sp, c, pm):
    # Two separate cheeks leave the slotted head open to contact.
    box(A,F+"/Body",(28,-62,69),(108,33,119),c["blue"],pm,3)
    box(A,F+"/Cap",(28,-62,126),(109,34,5),c["navy"],pm,1)
    box(A,F+"/Post",(-12,-52,78),(20,31,142),c["navy"],pm,2)
    box(A,F+"/Bridge",(-7,-26,144),(18,55,11),c["silver"],pm,2)
    box(A,F+"/Arm",(24,-45,144),(78,10,11),c["silver"],pm,1)
    A.make_collider(A.prism(F+"/Pin",(0,0,.129),.008,.023,c["silver"]),pm,.00025)
    brass=A.pmat("needle",.21,.19,"min")
    for i,k in enumerate(VALVES):
        h=sp["heads"][i]
        n=ROOT+"/Needle_"+k
        p=PARTS[k]
        b=base(A,n,h)
        a=sp["slots"][i]
        S.rigid(A,p,h,a,.012)
        A.make_collider(A.prism(p+"/Hub",(0,0,-.0041),.0041,.0016,c["gold"]),brass,.00012)
        for side in (1,-1):
            pts=[(.0041*math.cos(v),side*.0041*math.sin(v),z)
                 for v in np.linspace(math.asin(1.35/4.1),math.pi-math.asin(1.35/4.1),13)
                 for z in (-.0033,0)]
            A.make_collider(A.hull(p+("/North" if side==1 else "/South"),pts,c["gold"]),brass,.0001)
        depth=sp["settings"][i]
        j=bearing(A,n+"/Thread",b,p,"Z",(depth-540,depth),0,0,100.,.009,yaw=a)
        j.CreateMaxJointVelocityAttr(600.)
        well=F+"/Boss"+k
        A.xform(well,mm((19+i*34,-62,134)))
        A.xform(well+"/Ring",(0,0,0))
        for l in range(16):
            ang=(l-.5)*math.pi/8
            pts=[mm((r*math.cos(v),r*math.sin(v),z)) for r in (4.6,7.6)
                 for v in (ang,ang+math.pi/8) for z in (-5.5,9)]
            A.make_collider(A.hull(well+f"/Segment{l}",pts,c["silver"]),pm,.00015)
            A.hull(well+f"/Ring/L{l}",[mm((r*math.cos(v),r*math.sin(v),9.15))
                   for r in (4.6,7.6) for v in (ang,ang+math.pi/8)]+
                   [mm((r*math.cos(v),r*math.sin(v),8.85))
                   for r in (4.6,7.6) for v in (ang,ang+math.pi/8)],c["white"])
        show(A.stage,well+"/Ring",depth>=RING_DEPTH_DEG)

def show(stage,path,visible):
    prim=stage.GetPrimAtPath(path)
    UsdGeom.Imageable(prim).CreateVisibilityAttr().Set("inherited" if visible else "invisible")

def needles(env):
    sp=env.spec
    if not hasattr(env,"_prev"):
        env._prev=list(sp["slots"])
        env._pressure=[0.,0.]
        env._deg=list(sp["settings"])
    for i,k in enumerate(VALVES):
        a=yaw(env.part_state(k))
        old=env._deg[i]
        env._deg[i]-=(a-env._prev[i]+180)%360-180
        # Each translating needle displaces oil into its own restricted
        # compensation chamber. Differential pressure relaxes through the bleed.
        env._pressure[i]=math.exp(-1/(30*.65))*env._pressure[i]+4*(env._deg[i]-old)
        env._prev[i]=a
        if (old>=RING_DEPTH_DEG)!=(env._deg[i]>=RING_DEPTH_DEG):
            show(env.stage,F+"/Boss"+k+"/Ring",env._deg[i]>=RING_DEPTH_DEG)
    a,b=[.35+1.75*min(1.,max(0.,v/540)) for v in env._deg]
    if sp["sweep"]: a,b=b,a
    return .86*a+.14*b,.18*a+.82*b


SEG = dict(zip("0123456789- STAL",("abcdef","bc","abdeg","abcdg","bcfg","acdfg",
                                  "acdefg","abc","abcdefg","abcdfg","g","","acdfg","defg","abcefg","def")))
SCREENS = ("Sweep","Latch")

def display(A,c,pm):
    box(A,F+"/Timer",(162,-132,30),(142,69,46),c["blue"],pm,4)
    box(A,F+"/Glass",(162,-132,54),(138,66,3),c["rubber"],pm,2)
    for i,name in enumerate(SCREENS):
        light = A.mat(name+"LED",(.92,.92,.9),.25,0,emissive=((.14,2.4,2.2),(2.6,.86,.12))[i])
        cx=127+70*i
        # Symbols above the two readouts depict the long and short arcs.
        for j in range(2):
            box(A,F+f"/Label{i}_{j}",(cx-20+20*j,-114,55.7),(17,2,.3),light if not i else c["navy"])
        box(A,F+f"/Label{i}_2",(cx+14,-114,55.7),(7,2,.3),light if i else c["navy"])
        for k in range(5):
            for s,(dx,dy) in zip("abcdefg",((0,9),(4.5,4.5),(4.5,-4.5),(0,-9),(-4.5,-4.5),(-4.5,4.5),(0,0))):
                path=F+f"/{name}{k}{s}"
                box(A,path,(cx+12*(k-2)+dx,-137+dy,55.85),(1.6,7.2,.5) if dx else (7.5,1.6,.5),light)
                show(A.stage,path,s=="g")
        box(A,F+"/"+name+"Dot",(cx-6,-148,55.85),(2,2,.5),light)
        show(A.stage,F+"/"+name+"Dot",False)

def write(env,i,value):
    env._times[i]=value
    s="STALL" if value=="STALL" else "-----" if value is None else f"{value:05.2f}".replace(".","")+" "
    for k,ch in enumerate(s):
        for seg in "abcdefg":
            show(env.stage,F+f"/{SCREENS[i]}{k}{seg}",seg in SEG[ch])
    show(env.stage,F+"/"+SCREENS[i]+"Dot",isinstance(value,float))

def timer(env,a,touch):
    a=round(a,5)
    t=round(float(env.world.current_time),5)
    if not hasattr(env,"_times"):
        env._times=[None,None]
        env._arm=False
        env._start=env._split=None
        env._angle=a
        env._timer_t=t
    prev,env._angle=env._angle,a
    previous_t,env._timer_t=env._timer_t,t
    def at(deg):
        return t-(t-previous_t)*(deg-a)/(prev-a)
    if touch:
        env._arm=False
        env._start=env._split=None
    elif a>=RELEASE_DEG-MARK_ALLOWANCE_DEG:
        env._arm=True
    elif env._arm:
        if prev>80>=a:
            env._start=at(80)
        if env._start is not None and prev>15>=a:
            env._split=at(15)
            write(env,0,round(env._split-env._start,2))
            write(env,1,None)
        if env._split is not None:
            if prev>1>=a or t-env._split>=4+1/30:
                end=at(1)-env._split if prev>1>=a else 5.
                write(env,1,round(end,2) if round(end,2)<=4 else "STALL")
                env._arm=False
                env._start=env._split=None

def on_contact_wants(u,v):
    return ((u in VALVES or u=="ear") and v.startswith(("tool:","robot:"))
            or v=="tongue" and u.startswith("robot:")
            or u=="tongue" and v.startswith("tool:"))

def on_contact(env,u,v,points,friction=()):
    # Axial moment of the blade's normal reactions about each spindle.
    if not on_contact_wants(u,v): return
    if "tongue" in (u,v):
        if not hasattr(env,"_heels"): env._heels={}
        env._heels.setdefault(v if u=="tongue" else u,[]).extend(points)
        return
    if u=="ear":
        # Collider order is unspecified. Retain points to locate the line of
        # pressure, and use the signed net pair force from contact_tick below.
        if not hasattr(env,"_pads"): env._pads={}
        env._pads.setdefault(v,[]).extend(points)
        return
    x,y,_=env.spec["heads"][VALVES.index(u)]
    if not hasattr(env,"_moments"): env._moments={"a":0.,"b":0.}
    for (px,py,_),(ix,iy,_) in points:
        env._moments[u]+=30*((px-x)*iy-(py-y)*ix)

def gauges(env,angle,lift):
    if not hasattr(env,"_stripe"):
        env._stripe=False
        env._moments={"a":0.,"b":0.}
        env._lamps=set()
        env._warn_until={"Pressure":-1., "PinStrain":-1.}
    twist=0.
    load=net_pull=side=up=moment_x=moment_z=0.
    c,s=math.cos(math.radians(angle)),math.sin(math.radians(angle))
    hx,hy,hz=env.spec["hinge"]
    touched=[]
    for pair,report in env.contact_tick.items():
        u,v=pair.split("|")
        if u.startswith(("tool:","robot:")): part,sign=v,-1
        elif v.startswith(("tool:","robot:")): part,sign=u,1
        else: continue
        if part not in PARTS and part!="frame": continue
        fx,fy,fz=[sign*q/8 for q in report["net"]]
        if round(math.hypot(fx,fy,fz),3)>.005: touched.append(part)
        if part=="ear":
            net_pull+=fy*c-fx*s
            pull=max(0.,fy*c-fx*s)
            load+=pull
            points=getattr(env,"_pads",{}).get(v if u=="ear" else u,())
            total=ax=az=0.
            for (x,y,z),(ix,iy,_) in points:
                w=abs(iy*c-ix*s)
                total+=w
                ax+=w*1000*((x-hx)*c+(y-hy)*s)
                az+=w*1000*(z-hz)
            if total:
                moment_x+=pull*(ax/total-env.spec["rivet_mm"])
                moment_z+=pull*(az/total-env.spec["rivet_z_mm"])
        if part=="tongue":
            side+=math.hypot(fx,fy)
            if fz>0:
                up+=fz
                points=getattr(env,"_heels",{}).get(v if u=="tongue" else u,())
                total=ax=0.
                for (x,y,_),(_,_,iz) in points:
                    total+=abs(iz)
                    ax+=abs(iz)*1000*((x-hx)*c+(y-hy)*s)
                if total:
                    twist+=fz*(ax/total-env.spec["shoe_mm"])
    env._heels={}
    env._pads={}
    # The guide carries the first 3.3 N. Only the excess bends the backup pin.
    dx=moment_x/load if load else 0.
    # The sloped backing strip transfers contact from pilot to working land.
    # Use actual joint travel, including on an unlatched, swinging leaf.
    ear=env.part_state("ear")["pos"]
    leaf=env.part_state("leaf")["pos"]
    travel=1000*((ear[1]-leaf[1])*c-(ear[0]-leaf[0])*s)
    transfer=min(1.,max(0.,(travel-1.85)/.60))
    height_change=transfer*(env.spec["working_z_mm"]-env.spec["rivet_z_mm"])
    dz=moment_z/load-height_change if load else 0.
    bend=math.hypot(dx,dz)*max(0.,load-3.3)
    lamps=set()
    # The lower guide supports the tab until it runs out of overlap.
    web=abs(twist)*min(1.,max(0.,(lift-1.5)/2))
    if up>=.5:
        if abs(twist)<=.65*up: lamps.add("Balanced")
        else: lamps.add("HeelIn" if twist>0 else "HeelOut")
    pressure=max(map(abs,env._pressure))
    if transfer>=1.: lamps.add("Working")
    now=float(env.world.current_time)
    for name,value,limit in (("Pressure",pressure,env.spec["diaphragm_limit_kPa"]),
                             ("PinStrain",bend,env.spec["pin_limit_Nmm"])):
        if value>=.50*limit:
            env._warn_until[name]=now+.65
        if now<=env._warn_until[name]:
            lamps.add(name)
    if lift>=3.9: lamps.add("Clear")
    if load>=.8:
        if abs(dx)>.42: lamps.add("In" if dx>0 else "Out")
        if abs(dz)>.42: lamps.add("Lower" if dz>0 else "Higher")
        if not (lamps & {"In","Out","Lower","Higher"}): lamps.add("Centre")
    if web>=1.2: lamps.add("Over")
    if side>=.7: lamps.add("Side")
    if ("Pressure" in lamps)!=("Pressure" in env._lamps):
        env.event("pressure_lamp", lit="Pressure" in lamps,
                  valve_kPa=dict(zip(VALVES, (round(p,4) for p in env._pressure))))
    for name in lamps ^ env._lamps:
        show(env.stage,F+"/Lamp"+name,name in lamps)
    env._lamps=lamps
    if ("Side" in lamps)!=env._stripe:
        env._stripe="Side" in lamps
        show(env.stage,PARTS["tongue"]+"/Stripe",env._stripe)
    seat={k:round(abs(env._moments[k]),6) if env._deg[i]>=539.5 else 0.
          for i,k in enumerate(VALVES)}
    env._moments={"a":0.,"b":0.}
    timer(env,angle,bool(touched))
    return dict(angle=round(angle,5),lift=round(lift,4),depth=[round(q,4) for q in env._deg],
                ear_N=round(net_pull,4),ear_travel_mm=round(travel,4),up_N=round(up,4),bend_Nmm=round(bend,4),
                web_Nmm=round(web,4),pressure_kPa=round(pressure,4),
                valve_kPa={k:round(p,4) for k,p in zip(VALVES,env._pressure)},
                lamps=sorted(lamps),side_N=round(side,4),seat_Nm=max(seat.values()),valve_seat_Nm=seat,
                display=list(env._times))

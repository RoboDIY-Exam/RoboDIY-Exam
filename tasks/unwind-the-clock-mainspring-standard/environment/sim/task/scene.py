"""A clock in its let-down stand. Lengths are metres and forces are SI."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S
from robodiy_sim import bimanual as BIM
from robodiy_sim.env import quat_to_mat

TASK_ID = "unwind-the-clock-mainspring"
TITLE = "Unwind the mainspring of a clock"
GOAL = "Let down the clock mainspring under restraint and prove that the arbor has run down."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = 0.80
Z = BT + 0.074
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
FAST_CONTACTS = True
IK_SMOOTH = True
MAIN_CAM = ((1.25, -0.38, 1.55), (0.39, 0.0, 0.93), 28.0)
PIP_OFF = (0.060, 0.030, 0.207)
PIP_FOCAL = 38.0
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
MECH = ROOT + "/Movement"
BEARING = MECH + "/ArborBearing"
PIVOT = MECH + "/ClickPivot"
PARTS = {"arbor": MECH + "/Arbor", "click": MECH + "/Click"}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [BEARING, PIVOT, MECH + "/FixToStand"]
STIFFNESS = 0.055
PIVOT_Y, PIVOT_Z = .0215, .023
TAIL_Y = .075
TAIL_R = TAIL_Y - PIVOT_Y
TAIL_Z = Z + PIVOT_Z - .0015
CLEAR_DEG, SEAT_DEG = 11.7, 1.5
SQUARE_TOP = .026
DRIVE_LAND = .0038
PILOT_NECK = .0006
THRUST_LAMP = ROOT + "/Stand/ThrustLamp"
THRUST_WARNING_N = 10.


def make_spec(seed, variant=None):
    rng = np.random.default_rng(18200 + int(seed))
    xy = np.round([rng.uniform(.440, .468), rng.uniform(-.015, .015)], 5).tolist()
    station = {"center_xy": [-.05, -.92], "top_z": BT + .30, "opening": [.25,.15], "depth": .27}
    return {"task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BT,
            "robot_base": [0., -.32, BT+.012], "clear_top_z": Z+.10,
            "arms": {"right": {"base": [0., -.32, BT+.012], "station_key": "station"},
                     "left": {"base": [0., .32, BT+.012], "station_key": "station_left"}},
            "axis_xy": xy, "square_yaw_deg": round(float(rng.uniform(-40,40)), 3),
            "wind_deg": round(float(rng.uniform(270,540)), 3),
            "shoulder_depth": round(.015 - .009*float(rng.random()), 5),
            "hidden": ["wind_deg (wind above free rest)", "depth of the winding shoulder"],
            "station": station, "station_left": dict(station, center_xy=[-.05,.92])}


def add_backdrop(A, spec):
    A.box("/World/Workshop/Floor", (0,0,-.006), (8,8,.012), A.mat("Stone", (.35,.34,.31)), .001)
    A.box("/World/Workshop/Wall", (-1.8,0,1.6), (.1,6,3.2), A.mat("Plaster", (.64,.62,.52)), .001)
    return {"room": "repair bench"}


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


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.24, .29, .26), .74, .13)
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
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.64, 0.62
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


def box(A, path, center, size, material, pm):
    A.box(path, center, size, material, min(.0004, min(size)/5))
    A.collider_box(path + "Col", center, size, pm, .00012)


def hull(A, path, xy, z0, z1, material, pm):
    h = A.hull(path, [(x,y,z) for x,y in xy for z in (z0,z1)], material)
    A.make_collider(h, pm, .00010)


def rotate(poly, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return [(c*x-s*y,s*x+c*y) for x,y in poly]


def add_arbor(A, spec, brass, steel, pm):
    x,y = spec["axis_xy"]
    path = PARTS["arbor"]
    prim = S.rigid(A, path, (x,y,Z), 0., .083)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(.000025,.000025,.000036))
    web = A.prism(path+"/Web", (0,0,0), .0198, .005, brass, 48)
    A.make_collider(web,pm,.00010)
    tip = A.mat("ToothEnds", (.86,.63,.23),.26,.78)
    # Cross sections at the root, boundary of the tip band, and crest.
    def section(r):
        u = (r-.0196)/.0049
        return [(-.00325 + .00385*u,r), (.0024*u,r)]
    for k in range(24):
        for name,r0,r1,mat in [("Flank",.0196,.0235,brass),("Tip",.0235,.0245,tip)]:
            poly = section(r0) + section(r1)[::-1]
            hull(A,path+f"/{name}{k:02}",rotate(poly,k*15),0. if name == "Tip" else -.0025,.0025,mat,pm)
    A.prism(path+"/Hub", (0,0,.006), .0042,.012,steel,32)
    # A service extension locates on a pinned brass pilot. Its buried steel
    # flats carry the working torque. The shoulder transmits end thrust.
    seat = SQUARE_TOP - spec["shoulder_depth"]
    shoulder = A.prism(path+"/Shoulder", (0,0,seat-.001), .0072,.002,steel,48)
    A.make_collider(shoulder,pm,.00010)
    A.prism(path+"/ShoulderBoss", (0,0,(seat-.002)/2), .0042,seat-.002,steel,32)
    for name,h,z0,z1,mat in [
        ("DriveLand",.0025,seat,seat+DRIVE_LAND,steel),
        ("Pilot",.00230,seat+DRIVE_LAND+PILOT_NECK,SQUARE_TOP,brass),
    ]:
        face = [(-h,-h),(h,-h),(h,h),(-h,h)]
        hull(A,path+"/"+name,rotate(face,spec["square_yaw_deg"]),z0,z1,mat,pm)
    neck = A.prism(path+"/PilotPin",(0,0,seat+DRIVE_LAND+PILOT_NECK/2),.00105,PILOT_NECK,brass,24)
    A.make_collider(neck,pm,.00010)
    A.box(path+"/Index",(.012,0,.00261),(.014,.0018,.0002),A.mat("BlueIndex",(.01,.08,.32)),.00005)
    A.box(path+"/IndexEdge",(.0155,.00066,.00276),(.007,.0004,.0001),A.mat("IndexIvory",(.96,.92,.71)),.00002)


def add_click(A,spec,bronze,pm):
    x,y=spec["axis_xy"]
    p=PARTS["click"]
    body=S.rigid(A,p,(x,y+PIVOT_Y,Z+PIVOT_Z),0.,.009)
    UsdPhysics.MassAPI(body).CreateDiagonalInertiaAttr(Gf.Vec3f(.000009,.000003,.000009))
    def local(x,r): return (x,r-PIVOT_Y)
    # The narrow shoe meets the backed flank below the vulnerable outer band.
    foot=[local(.00072,.0205),local(.00187,.0205),local(.00299,.0228),local(.00184,.0228)]
    hull(A,p+"/Shoe",foot,-PIVOT_Z-.0024,-PIVOT_Z+.004,bronze,pm)
    box(A,p+"/Stem",(.00175,.00015,-.010),(.0024,.0025,.019),bronze,pm)
    box(A,p+"/Lever",(.001,TAIL_R/2-.002,0),(.003,TAIL_R-.003,.0028),bronze,pm)
    box(A,p+"/Tail",(0,TAIL_R,0),(.009,.008,.003),bronze,pm)
    A.box(p+"/Witness",(.0002,TAIL_R,.0016),(.008,.001,.0002),A.mat("WhiteEnamel",(.98,.94,.74)),.00005)


def add_task(A,spec):
    x,y = spec["axis_xy"]
    steel = A.mat("BluedSteel",(.12,.17,.24),.29,.75)
    brass = A.mat("WheelBrass",(.73,.49,.16),.42,.51)
    bronze = A.mat("ClickBronze",(.69,.30,.13),.38,.63)
    glass = A.mat("Polycarbonate",(.90,.97,1.0),.45,0.,opacity=.035)
    pm = A.pmat("movement",.16,.12,combine="min")
    edge = A.mat("GlassGroundEdge",(.42,.69,.71),.54,.15)
    guardpm = A.pmat("guard",.28,.22)
    frame=ROOT+"/Stand"
    A.xform(frame,(x,y,Z),0.)
    base=A.mat("StandEnamel",(.09,.23,.21),.41,.31)
    box(A,frame+"/Foot",(0,.020,-.067),(.145,.180,.014),base,guardpm)
    box(A,frame+"/Block",(0,.016,-.041),(.113,.15,.039),base,guardpm)
    box(A,frame+"/BackPlate",(0,.016,-.018),(.115,.152,.006),brass,pm)
    A.prism(frame+"/Barrel",(0,0,-.0095),.028,.009,brass,48)
    for i,(xx,yy) in enumerate([(-.049,-.047),(.049,-.047),(-.049,.082),(.049,.082)]):
        box(A,frame+f"/Pillar{i}",(xx,yy,.011),(.007,.007,.052),steel,guardpm)
        A.prism(frame+f"/Screw{i}",(xx,yy,.040),.0038,.002,brass,12)
    # The two half-panels meet a continuous circular well. A separate narrow
    # service slot admits a lift beneath the tail, and its bridge arrests a skid.
    top,th=.039,.003
    gi=frame+"/Guard"
    for nm,cx,cy,w,d in [
        ("West",-.033,0,.042,.107),("East",.033,0,.042,.107),
        ("Front",0,-.033,.024,.041),("Back",0,.033,.024,.041),
        ("SlotL",-.028,.08475,.052,.0625),("SlotR",.028,.08475,.052,.0625),
        ("End",0,.115,.004,.002)]:
        z = .0465 if nm in ("SlotL","SlotR","End") else top
        A.collider_box(gi+nm+"Col",(cx,cy,z-th/2),(w,d,th),guardpm,.00012)
    # Polished antireflective faces leave the index and shoe visible through
    # the guard. Draw the ground edges, perimeter and slot lips at their true heights.
    for nm,cx,cy,z,w,d in [("NearEdge",0,-.053,top,.108,.0016),
                             ("FarEdge",0,.115,.0465,.108,.0016),
                             ("WestEdge",-.0535,.031,top,.0014,.168),
                             ("EastEdge",.0535,.031,top,.0014,.168),
                             ("SlotWest",-.00255,.08475,.0465,.0011,.0625),
                             ("SlotEast",.00255,.08475,.0465,.0011,.0625)]:
        A.box(gi+nm,(cx,cy,z-.0008),(w,d,.0016),edge,.00025)
    # Thin side walls close off horizontal approaches below the guard.
    for nm,cx,cy,w,d in [("LeftWall",-.0538,.0312,.0015,.170),
                           ("RightWall",.0538,.0312,.0015,.170),
                           ("NearWall",0,-.053,.108,.0015),
                           ("FarWall",0,.115,.108,.0015)]:
        A.collider_box(gi+nm,(cx,cy,.012),(w,d,.054),guardpm,.00012)
    box(A,frame+"/SlotFloor",(0,.098,-.018),(.109,.036,.006),base,guardpm)
    for i,(wx,wy,r) in enumerate([(-.033,-.010,.012),(-.039,.010,.009),(.034,-.013,.0105)]):
        A.prism(frame+f"/Train{i}",(wx,wy,-.009),r,.0026,brass,48)
        A.prism(frame+f"/Pinion{i}",(wx,wy,-.007),.0033,.0021,steel,12)
        for k in range(12):
            a=math.pi*k/6
            A.prism(frame+f"/Recess{i}_{k}",(wx+.70*r*math.cos(a),wy+.70*r*math.sin(a),-.00763),
                    .0012,.0002,base,10)
    # Close the square around the circular bore, leaving sufficient running clearance.
    for k in range(24):
        pts=[]
        for k1 in (k,k+1):
            a=k1*2*math.pi/24
            c,s=math.cos(a),math.sin(a)
            rr=.0126/max(abs(c),abs(s))
            pts.extend([(.0088*c,.0088*s),(rr*c,rr*s)])
        hull(A,gi+f"Well{k}",[pts[i] for i in (0,1,3,2)],.013,top,steel,guardpm)
    bridge_z = TAIL_Z-Z + .01385
    box(A,gi+"Bridge",(0,.0806,bridge_z+.0012),(.010,.0034,.0024),glass,guardpm)
    box(A,frame+"/SeatMark",(.007,.075,TAIL_Z-Z+.003),(.003,.012,.0008),steel,pm)
    box(A,frame+"/ClearMark",(.007,.074,TAIL_Z-Z+.003+TAIL_R*math.sin(math.radians(CLEAR_DEG))),(.003,.012,.0008),bronze,pm)
    # Flush indicator on the guard. Only its illuminated face changes visibility.
    A.prism(frame+"/LampBezel",(.038,.006,top-.0005),.007,.001,steel,32)
    amber = A.mat("ThrustAmber",(1.,.38,.01),emissive=(1.,.33,.005))
    lamp = A.prism(THRUST_LAMP,(.038,.006,top+.0001),.0055,.0002,amber,32)
    UsdGeom.Imageable(lamp).MakeInvisible()
    add_arbor(A,spec,brass,steel,pm)
    add_click(A,spec,bronze,pm)
    return {"wheel": PARTS["arbor"], "click": PARTS["click"]}


def post_build(H,spec):
    info = dict(BIM.add_second_arm(H,spec,None))
    stage=H["stage"]
    x,y=spec["axis_xy"]
    mech=stage.GetPrimAtPath(MECH)
    UsdPhysics.ArticulationRootAPI.Apply(mech)
    a=PhysxSchema.PhysxArticulationAPI.Apply(mech)
    a.CreateEnabledSelfCollisionsAttr(True)
    a.CreateSleepThresholdAttr(0.)
    a.CreateSolverPositionIterationCountAttr(64)
    a.CreateSolverVelocityIterationCountAttr(8)
    base=UsdGeom.Xform.Define(stage,MECH+"/Plate")
    base.AddTranslateOp().Set(Gf.Vec3d(x,y,Z))
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
    m=UsdPhysics.MassAPI.Apply(base.GetPrim())
    m.CreateMassAttr(.5)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(.001,.001,.001))
    fix=UsdPhysics.FixedJoint.Define(stage,DECLARED_JOINTS[2])
    fix.CreateBody1Rel().SetTargets([base.GetPath()])
    fix.CreateLocalPos0Attr(Gf.Vec3f(x,y,Z))
    def hinge(path, part, axis, anchor, limits, target, stiffness, damping, cap):
        j=UsdPhysics.RevoluteJoint.Define(stage,path)
        j.CreateBody0Rel().SetTargets([base.GetPath()])
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
        j.CreateAxisAttr(axis)
        j.CreateLocalPos0Attr(Gf.Vec3f(*anchor))
        j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
        j.CreateLowerLimitAttr(limits[0])
        j.CreateUpperLimitAttr(limits[1])
        drv=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
        drv.CreateTypeAttr("force")
        drv.CreateStiffnessAttr(stiffness)
        drv.CreateDampingAttr(damping)
        drv.CreateMaxForceAttr(cap)
        drv.CreateTargetPositionAttr(target)
        drv.CreateTargetVelocityAttr(0.)
        return j
    # The limited multi-turn joint preserves wrap count; the drive goes slack at rest.
    rest=-spec["wind_deg"]
    bearing=hinge(BEARING,"arbor","Z",(0,0,0),(-1800.,1080.),rest,STIFFNESS*math.pi/180,.000055,2.)
    PhysxSchema.PhysxJointAPI.Apply(bearing.GetPrim()).CreateMaxJointVelocityAttr(180.)
    hinge(PIVOT,"click","X",(0,PIVOT_Y,PIVOT_Z),(0.,16.8),-120.,.00094,.00018,.15)
    return info


def angles(env):
    qw,qx,qy,qz=env.part_state("arbor")["quat_wxyz"]
    yaw=math.degrees(math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz)))
    qw,qx,qy,qz=env.part_state("click")["quat_wxyz"]
    lift=math.degrees(math.atan2(2*(qw*qx+qy*qz),1-2*(qx*qx+qy*qy)))
    return yaw,lift


def on_contact_wants(a,b):
    return (a in PARTS or b in PARTS) and ({a,b}=={"arbor","click"} or any(
        n.startswith(("tool:","robot:")) for n in (a,b)))


def on_contact(env,a,b,points,friction=()):
    sums=getattr(env,"_clock_impulses",None)
    if sums is None:
        sums=env._clock_impulses=[0.]*7
    cx,cy=env.spec["axis_xy"]
    tool=any(n.startswith(("tool:","robot:")) for n in (a,b))
    # The callback supplies the solver's collider order but its names are sorted.
    # Orient normal impulses into the convex face that receives them before summing.
    shoe,tail=getattr(env,"_click_centres",((.00185,.02165,Z+.0008),(0.,TAIL_Y,Z+PIVOT_Z)))
    seat_z = Z+SQUARE_TOP-env.spec["shoulder_depth"]
    for (px,py,z),(ix,iy,iz) in points:
        x,y=px-cx,py-cy
        r=math.hypot(x,y)
        torque=x*iy-y*ix
        if "arbor" in (a,b) and tool and z>=seat_z-.0003 and r<.0075:
            # Outside faces of the square: choose the impulse directed into the solid.
            moment = torque if x*ix+y*iy<0 else -torque
            sums[0]+=moment
            sums[1]+=math.sqrt(ix**2+iy**2+iz**2)
            if z > seat_z+DRIVE_LAND+PILOT_NECK/2:
                sums[5]+=moment
            # The exposed upper end faces all receive downward end thrust.
            # Axial normals have no sign ambiguity on these horizontal faces.
            if abs(iz)>math.hypot(ix,iy) and any(abs(z-face)<.0004 for face in
                    (seat_z, seat_z+DRIVE_LAND, Z+SQUARE_TOP)):
                sums[6]+=abs(iz)
        if r>=.0235 and abs(z-Z)<.003 and "arbor" in (a,b):
            # Retain the location of the strongest rim impulse in this frame.
            strength=abs(torque)/r
            if strength>getattr(env,"_crest_contact",(0.,0.))[0]:
                env._crest_contact=(strength,math.degrees(math.atan2(y,x))-90)
        if {a,b}=={"arbor","click"}:
            sign = 1 if (shoe[0]-x)*ix+(shoe[1]-y)*iy+(shoe[2]-z)*iz>=0 else -1
            sums[2 if r>=.0235 else 3]+=sign*torque/max(r,.001)
        elif "arbor" in (a,b) and tool and r>=.0235 and abs(z-Z)<.003:
            sums[2]+=torque/r if x*ix+y*iy<0 else -torque/r
        if "click" in (a,b) and tool and y>.060:
            sign = 1 if (tail[0]-x)*ix+(tail[1]-y)*iy+(tail[2]-z)*iz>=0 else -1
            sums[4]+=sign*iz


def boxes_overlap(offset, axes, tool_half, part_half):
    """Separating-axis test in the part frame. Columns of axes are the tool axes."""
    projection = np.abs(axes)
    if np.any(np.abs(offset) > part_half + projection @ tool_half):
        return False
    if np.any(np.abs(offset @ axes) > tool_half + part_half @ projection):
        return False
    # Skew edges can separate two boxes whose face projections all overlap.
    edge_axes = np.cross(np.eye(3)[:, None, :], axes.T).reshape(9, 3)
    radius = np.abs(edge_axes) @ part_half + np.abs(edge_axes @ axes) @ tool_half
    return bool(np.all(np.abs(edge_axes @ offset) <= radius + 1e-12))


def clearances(env, yaw, lift):
    """Test the mounted tools against the square and tail in their current poses."""
    x, y = env.spec["axis_xy"]
    a = math.radians(yaw + env.spec["square_yaw_deg"])
    c, s = math.cos(a), math.sin(a)
    square_axes = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    c, s = math.cos(math.radians(lift)), math.sin(math.radians(lift))
    tail_axes = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    targets = [
        ([x, y, Z+.017], square_axes, np.array([.0025, .0025, .009])),
        ([x, y+PIVOT_Y+TAIL_R*c, Z+PIVOT_Z+TAIL_R*s], tail_axes, np.array([.0045, .004, .0015])),
    ]
    clear = [True, True]
    cache = getattr(env, "_clock_bounds", {})
    env._clock_bounds = cache
    for arm in ("right", "left"):
        other = env.arms[arm] if arm != env.arm else None
        robot = other["robot"] if other else env.robot
        tool = other["tool"] if other else env.tool
        if tool not in cache:
            data = env.printed.get(tool, {})
            lo, hi = np.array(data.get("bbox_mm", [[-11,-58,0],[11,58,55]]), float) / 1000
            finger_pair = data.get("mount") == "finger_pair"
            if finger_pair:
                lo[1] = -hi[1]  # bounds of the two mirrored prints with the jaws closed
            center = (lo + hi) / 2
            center[2] += .066 if data.get("mount") == "flange_tool" else .0584
            cache[tool] = center, (hi - lo) / 2, finger_pair
        center, half, finger_pair = cache[tool]
        if finger_pair:
            left, right = robot.get_joint_positions()[-2:]
            center = center + [0, (left - right) / 2, 0]
            half = half + [0, (left + right) / 2, 0]
        pos, quat = robot.end_effector.get_world_pose()
        hand_axes = quat_to_mat(quat)
        tool_center = pos + hand_axes @ center
        for i, (part_center, part_axes, part_half) in enumerate(targets):
            if clear[i]:
                offset = part_axes.T @ (tool_center - part_center)
                clear[i] = not boxes_overlap(offset, part_axes.T @ hand_axes, half, part_half)
    return tuple(clear)


def damage_response(env, pilot, thrust, tip, yaw):
    """Three independent material failures on the existing arbor articulation."""
    if not hasattr(env,"_clock_damage"):
        env._clock_damage=set()
        env._clock_load_history=[]
    crest=getattr(env,"_crest_contact",(0.,0.))[1]
    env._crest_contact=(0.,0.)
    tooth=round(((crest-yaw+180)%360-180)/15)%24
    history=env._clock_load_history
    history.append((abs(pilot),thrust,abs(tip),tooth))
    del history[:-3]
    if len(history)<3:
        return
    for index,(part,limit) in enumerate((("pilot",.1005),("pivot_end",18.05),("tooth_lip",8.05))):
        if part in env._clock_damage:
            continue
        middle=sorted(history,key=lambda frame:frame[index])[1]
        if middle[index]<=limit:
            continue
        env._clock_damage.add(part)
        env.event("part_damaged",part=part,load=round(middle[index],6))
        if part=="pivot_end":
            drive=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(BEARING),"angular")
            drive.GetDampingAttr().Set(.002)
        else:
            # The separated pilot or fractured lip can no longer transmit load.
            name="Pilot" if part=="pilot" else f"Tip{middle[3]:02}"
            face=env.stage.GetPrimAtPath(PARTS["arbor"]+"/"+name)
            UsdPhysics.CollisionAPI(face).GetCollisionEnabledAttr().Set(False)
            UsdGeom.Imageable(face).MakeInvisible()


def extra_state(env):
    yaw,lift=angles(env)
    c,s=math.cos(math.radians(lift)),math.sin(math.radians(lift))
    env._click_centres=((.00185,PIVOT_Y+.00015*c+.0222*s,Z+PIVOT_Z+.00015*s-.0222*c),
                        (0.,PIVOT_Y+TAIL_R*c,Z+PIVOT_Z+TAIL_R*s))
    previous,turn=getattr(env,"_wheel_turn",(0.,0.))
    turn+=(yaw-previous+180)%360-180
    env._wheel_turn=yaw,turn
    wound = env.spec["wind_deg"]+turn>0
    if wound != getattr(env,"_clock_wound",True):
        drive=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(BEARING),"angular")
        drive.GetStiffnessAttr().Set(STIFFNESS*math.pi/180 if wound else 0.)
    env._clock_wound=wound
    torque,drive,tip,flank,tail,pilot,thrust=[v*30 for v in getattr(env,"_clock_impulses",[0.]*7)]
    env._clock_impulses=[0.]*7
    warning = thrust >= THRUST_WARNING_N
    if warning != getattr(env, "_thrust_warning", False):
        lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(THRUST_LAMP))
        lamp.GetVisibilityAttr().Set(UsdGeom.Tokens.inherited if warning else UsdGeom.Tokens.invisible)
    env._thrust_warning = warning
    damage_response(env,round(abs(pilot),6),round(thrust,4),round(abs(tip),4),yaw)
    square,tail_free = clearances(env,yaw,lift)
    return {"square_clear":square,"tail_clear":tail_free,"turn_deg":round(turn,4),"click_deg":round(lift,4),
            "spring_Nm":round(STIFFNESS*max(0.,math.radians(env.spec["wind_deg"]+turn)),6),
            "support_Nm":round(torque,6),"square_contact_N":round(drive,4),
            "pilot_Nm":round(abs(pilot),6),"end_thrust_N":round(thrust,4),"thrust_warning":warning,
            "tip_N":round(abs(tip),4),"flank_N":round(abs(flank),4),"tail_N":round(max(0.,tail),4)}


def privileged_observation(env):
    x,y=env.spec["axis_xy"]
    yaw,lift=angles(env)
    return {"objects":{"square":{"top_xyz":[x,y,Z+.026],"yaw_deg":round(yaw+env.spec["square_yaw_deg"],4),
                                 "width_m":.005,"wheel_deg":round(yaw,4)},
                       "click":{"angle_deg":round(lift,4),"tail_radius_m":TAIL_R,
                                "seated_tail_underside_xyz":[x,y+TAIL_Y,TAIL_Z]}},
            "fixtures":{"well_top_z":Z+.039,"slot_width_m":.004,"clear_deg":CLEAR_DEG,
                        "seat_deg":SEAT_DEG,"pitch_deg":15.}}


def name_of(p):
    if "Guard" in p: return "guard"
    if "/Stand/" in p: return "stand"
    if "/Bench/" in p: return "bench"
    return None


def public_inventory(open_set=True):
    return [{"id":"T00","name":"stock fingers","kind":"parallel_jaw"},
            {"id":"printer","name":"3D printer","notes":"See printer.md for mounts and materials."}]


def CAMERAS(spec):
    return {"overview":MAIN_CAM,"wheel":((.455,.005,1.095),(.455,.005,Z),42.),
            "tail":((.57,.14,1.005),(.455,.068,.901),42.)}

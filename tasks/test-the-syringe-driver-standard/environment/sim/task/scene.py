"""Dry syringe-driver service fixture. All moving pieces carry mass and gravity.

The carriage and the radial half-nut run on separate guides. Physical teeth
transmit the motor force. Jaw contacts, flange ledges and the scale follower
are independent load paths.
"""
import math
from statistics import median

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics

from robodiy_sim import author as S

TASK_ID = "test-the-syringe-driver"
TITLE = "Prepare and test a syringe driver"
GOAL = "Use the dry service syringe to verify carriage pickup and the drive's load alarm."
LEVEL = "hard"
ROOT = S.ROOT
MECH = ROOT + "/Mech/"
DECLARED_JOINTS = [MECH]
NAMES = ("barrel", "plunger", "plate", "spring", "clamp", "carriage", "rack", "nut",
         "catch_near", "catch_far", "rocker", "gauge")
PARTS = {n: ROOT + "/Moving/" + n for n in NAMES}
SEALABLE = {n: False for n in NAMES}
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
BT = .78
MAIN_CAM = ((1.06, -.91, 1.48), (.35, -.035, .855), 29.)
PIP_OFF = (.040, -.090, .065)
PIP_FOCAL = 42.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True
FOOTER = "Dry service fixture · physical tooth and catch engagement · displacement scale"
INTRO_LINE = "Load the barrel, pick up the plate, test the alarm and unload."
K_SCALE = 1700.
K_MOTOR = 52000.
PITCH = .004
HOLD_DELAY_S = 1.75
ROCKER_OVERTRAVEL_DEG = 1.6
ROCKER_STOP_LIMIT_N = 8.


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    o = [round(.492 + rng.uniform(-.012, .012), 6), round(.055 + rng.uniform(-.016, .016), 6), .855]
    return {"seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT,
            "datum": o, "nest": [o[0] + round(rng.uniform(-.009,.009),6), o[1] - .125, o[2]],
            "phase": round(rng.uniform(-.002,.002), 7), "initial_car": round(rng.uniform(-.122,-.113),6),
            "guide_lift_mm": round(9.1 - rng.uniform(0., 5.3), 3),
            "gauge_rest_mm": round(rng.uniform(12., 24.), 3),
            "switch_make_deg": [round(float(rng.uniform(1.5,11.5)),3) for _ in range(2)],
            "hidden": ["phase (axial phase of the lead screw)", "guide_lift_mm (transfer guide shim)",
                       "switch_make_deg (internal forward and reverse switch adjustments)"],
            "robot_base": [0., 0., BT + .008], "clear_top_z": .97,
            "station": {"center_xy": [-.02, -.60], "top_z": BT + .32, "opening": [.25,.15], "depth": .27}}


def workspace(spec):
    return {"x": [-.45,.95], "y": [-.80,.80], "z": [.775,1.53]}


def CAMERAS(spec):
    return {"overview": MAIN_CAM,
            "saddle": ((.549, -.085, .945), (.489,.055,.855), 40.),
            "transfer": ((.369,.275,.910), (.368,.108,.860), 44.),
            "carriage": ((.393,.139,.950), (.413,.071,.860), 34.),
            "bench_top": ((.448,-.03,1.24), (.448,-.02,.845), 28.),
            "rocker": ((.481,-.110,.908), (.459,.011,.837), 41.),
            "scale": ((.503,-.095,.895), (.478,.053,.857), 48.)}


def wp(origin, mm):
    return tuple(float(a + b*.001) for a,b in zip(origin,mm))


def dims(mm):
    return tuple(float(x*.001) for x in mm)


def box(A, path, ctr, size, look, pm=None):
    A.box(path, dims(ctr), dims(size), look, min(.0006, min(size)*.00015))
    if pm:
        A.collider_box(path+"Col", dims(ctr), dims(size), pm, .00014)


def cyl(A, path, ctr, rad, length, look, pm=None):
    prim = A.prism(path, dims(ctr), rad*.001, length*.001, look, 32, axis="X")
    if pm:
        A.make_collider(prim, pm, .00012)


def body(A, name, pos, mass, inertia):
    prim = S.rigid(A, PARTS[name], pos, 0, mass)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(inertia))
    return PARTS[name]


def slide(A, name, parent, offset, axis, limits, k=0., drag=0., cap=1e5, target=0.):
    """Prismatic guide. offset is the zero-travel point in its parent's frame."""
    j = UsdPhysics.PrismaticJoint.Define(A.stage, MECH+name)
    if parent:
        j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[parent])])
    j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,offset)))
    j.CreateAxisAttr(axis)
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(k)
    d.CreateDampingAttr(drag)
    d.CreateMaxForceAttr(cap)
    d.CreateTargetPositionAttr(target)
    d.CreateTargetVelocityAttr(0.)


def hinge(A, name, parent, offset, axis, limit, k, damp):
    j = UsdPhysics.RevoluteJoint.Define(A.stage, MECH+name)
    if parent:
        j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[parent])])
    j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,offset)))
    j.CreateAxisAttr(axis)
    j.CreateLowerLimitAttr(-limit)
    j.CreateUpperLimitAttr(limit)
    j.CreateCollisionEnabledAttr(False)
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(k)
    drive.CreateDampingAttr(damp)
    drive.CreateTargetPositionAttr(0.)


def materials(A):
    colors = {"case": (.72,.80,.80), "navy": (.035,.09,.15), "metal": (.47,.54,.59),
              "teal": (.025,.44,.42), "amber": (.97,.52,.055), "white": (.94,.95,.91),
              "blue": (.10,.32,.64), "black": (.045,.054,.061), "orange": (.88,.23,.07)}
    m = {n:A.mat(n,c,.38,.55 if n=="metal" else .05) for n,c in colors.items()}
    m["glass"] = A.mat("CyanBarrel", (.48,.79,.83), .25, opacity=.35)
    m["pm"] = A.pmat("Housing", .35,.27)
    m["grip"] = A.pmat("GripFlat", .85,.75)
    m["slide"] = A.pmat("InstrumentSlide", .035,.025,"min")
    return m


def add_saddle(A, sp, m):
    o = sp["datum"]
    P = ROOT+"/Driver"
    A.xform(P,o)
    def b(n,c,s,mat="case",physics=True):
        box(A,P+"/"+n,c,s,m[mat],m["pm"] if physics else None)
    b("Housing",(-24,0,-49),(268,101,49))
    b("RearSupport",(-8.1,0,-15),(1.8,13,16.4),"teal")
    b("SaddleFront",(57,0,-18),(28,22,16))
    for side,tag in [(-1,"Near"),(1,"Far")]:
        y = side*16.5
        b("Floor"+tag,(0,y,-16),(14,9,16),"metal")
        for i,sign in enumerate((-1,1)):
            b("Ledge"+tag+str(i),(sign*4.4,y,-6.25),(5.25,9,3.5),"teal")
        b("SaddleEdge"+tag,(50,side*12.8,-11),(43,5,20),"teal")
        for i in range(5):
            b("Band"+tag+str(i),(-68+2*i,side*20,-23.91),(1.15,7,.22),"amber",False)
    # The two ear inspection windows remain visible below the raised clamp.
    b("ClampPost",(9,32,2),(10,4,46),"navy")
    p = wp(o,(0,0,18))
    C = body(A,"clamp",p,.11,.000035)
    for sign,tag in [(-1,"Near"),(1,"Far")]:
        box(A,C+"/Shoe"+tag,(0,sign*16.5,4.6),(2.5,8,3),m["teal"],m["slide"])
    box(A,C+"/Bridge",(0,0,7.6),(3,42,3),m["teal"],m["pm"])
    box(A,C+"/Spar",(4.4,21,7.6),(11.8,5,3),m["teal"],m["pm"])
    box(A,C+"/Latch",(9,24,7.6),(11,11,4),m["amber"],m["pm"])
    slide(A,"clamp",None,o,"Z",(-.0006,.018),1250.,16.,15.,.018)
    for i in range(3):
        cyl(A,P+"/Guide"+str(i),(-85,(i-1)*14,-19.8),2.1,132,m["metal"])
    # Raised loading tray with a narrow opening at the collar.
    T = ROOT+"/Tray"
    A.xform(T,sp["nest"])
    box(A,T+"/Plinth",(10,0,-44),(125,57,61),m["navy"],m["pm"])
    for i,x in enumerate((0,57)):
        box(A,T+"/Rest"+str(i),(x,0,-12 if i else -10.7),
            (12 if i else 2.8,23 if i else 41,4 if i else 5.4),m["teal"],m["pm"])
    box(A,T+"/RearSupport",(-8.1,0,-10.5),(1.8,13,7.4),m["teal"],m["pm"])
    for sign in (-1,1):
        for k,(x,l) in enumerate(((-18,21.2),(48,82))):
            box(A,T+f"/Cheek{int(sign>0)}{k}",(x,sign*16,-1),
                (l,5,25),m["case"],m["pm"])
        box(A,T+f"/EarGuard{int(sign>0)}",(2.5,sign*24,0),(9.6,5,23),m["case"],m["pm"])
    lamp = A.mat("AlarmGlass", (.28,.075,.030), .25)
    lit = A.mat("AlarmLit", (.95,.18,.025), .2, emissive=(8.,.6,.06))
    box(A,P+"/AlarmLens",(26,-37,-23),(12,8,3),lamp)
    box(A,P+"/AlarmOn",(26,-37,-22.2),(12.2,8.2,2),lit)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(P+"/AlarmOn")).MakeInvisible()
    return P


def add_syringe(A, sp, m):
    o=sp["nest"]
    P=body(A,"barrel",o,.165,.00014)
    # The test weight and coil are concentrated at the capped end of the tube.
    mass=UsdPhysics.MassAPI(A.stage.GetPrimAtPath(P))
    mass.CreateCenterOfMassAttr(Gf.Vec3f(.044,0,0))
    cyl(A,P+"/Tube",(35,0,0),10,64,m["glass"])
    # Longitudinal seams border the two clear inspection windows. Their stress marks
    # are attached to the tube, so they follow the syringe after a crush.
    for side, tag in ((-1, "Near"), (1, "Far")):
        for edge in (-1, 1):
            z_edge = edge * math.sqrt(10.**2 - 4.**2)
            A.curve(P+f"/Seam{tag}{int(edge>0)}",
                    [dims((x, side*4., z_edge)) for x in (3,67)], .0003, m["teal"])
        points = [dims((x, side * math.sqrt(10.1**2 - z*z), z))
                  for x,z in ((20,-2),(24,2),(26,0),(30,4),(34,1))]
        mark = A.curve(P+"/Craze"+tag, points, .00045, m["white"])
        UsdGeom.Imageable(mark).MakeInvisible()
    for i in range(16):
        angles=(i*math.pi/8,(i+1)*math.pi/8)
        pts=[dims((x,r*math.cos(a),r*math.sin(a))) for x in (3,67) for a in angles for r in (8.1,10)]
        hull=A.hull(P+f"/Wall{i}",pts)
        A.make_collider(hull,m["pm"],.00014)
        UsdGeom.Imageable(hull).MakeInvisible()
    box(A,P+"/TubeBase",(36,0,-8.9),(63,8,2.2),m["teal"],m["pm"])
    cyl(A,P+"/End",(69,0,0),10,4,m["teal"],m["pm"])
    cyl(A,P+"/Cap",(75,0,0),4.5,9,m["metal"],m["pm"])
    box(A,P+"/Flange",(0,0,-2.45),(2.4,41,11.1),m["white"],m["pm"])
    for i,sign in enumerate((-1,1)):
        box(A,P+f"/FlangeRib{i}",(-1.67,sign*13,1.8),(1.26,8,10),m["white"],m["pm"])
    for tag,sgn in (("Near",-1),("Far",1)):
        pts=[dims((1.24,sgn*y,z)) for y,z in ((20,1),(17,0),(18,-2),(15,-4),(15,-6))]
        crack=A.curve(P+"/Crack"+tag,pts,.00035,m["black"])
        UsdGeom.Imageable(crack).MakeInvisible()
    box(A,P+"/Grip",(-4.8,0,.3),(5.2,20,12),m["navy"],m["grip"])
    box(A,P+"/Lip",(-8.1,0,.3),(1.6,24,14),m["teal"],m["pm"])
    # Dry calibration marks on the exposed stem side, 2 N per division past the dead band.
    box(A,P+"/Scale",(-28,-8.4,-3),(31,2.4,4),m["navy"])
    box(A,P+"/ScaleBracket",(-11,-8.4,-3),(8,2.4,4),m["navy"])
    for n in range(10):
        x=-40 if n==0 else -40+2+2*n/1.7
        box(A,P+f"/Tick{n}",(x,-8.4,-.94),(.28,2.2,.15),m["white" if n!=8 else "orange"])
    segments=[(0,.80,.82,.14),(.42,.41,.14,.70),(.42,-.41,.14,.70),
              (0,-.80,.82,.14),(-.42,-.41,.14,.70),(-.42,.41,.14,.70),(0,0,.82,.14)]
    for k,(x,lit) in enumerate(((-40,"012345"),(-29.25,"12"),(-28.05,"023456"))):
        for i in map(int,lit):
            dx,dz,w,h=segments[i]
            box(A,P+f"/Numeral{k}_{i}",(x+dx,-9.65,-2.75+dz),(w,.14,h),m["white"])
    for i in range(9):
        box(A,P+f"/Volume{i}",(9+6*i,-5,8.3),(.5,4,.5),m["navy"])
    r=body(A,"plunger",o,.12,.00007)
    cyl(A,r+"/Stem",(-23,0,0),2.2,50,m["metal"],m["slide"])
    box(A,r+"/PumpFoot",(4,0,0),(3,8,9),m["orange"],m["slide"])
    box(A,r+"/Index",(-40,-7.1,1.4),(.65,4,2.6),m["orange"])
    box(A,r+"/PointerArm",(-40,-3.2,1.4),(.65,6.5,1),m["orange"])
    slide(A,"plunger","barrel",(0.,0.,0.),"X",(-.0025,.018),11000.,1.,1.65)
    plate=body(A,"plate",wp(o,(-50,0,0)),.035,.000004)
    box(A,plate+"/ThumbPlate",(0,0,0),(3,29,14),m["blue"],m["slide"])
    hinge(A,"plate","plunger",(-.05,0.,0.),"Z",24.,.00013,.000015)
    spring=body(A,"spring",o,.06,.000018)
    box(A,spring+"/Follower",(9,0,0),(3,10,10),m["amber"],m["slide"])
    pts=[]
    for t in np.linspace(0,14*math.pi,170):
        pts.append(dims((11+t*.96,4.1*math.cos(t),4.1*math.sin(t))))
    A.curve(spring+"/Coil",pts,.0013,m["metal"])
    slide(A,"spring","barrel",(0.,0.,0.),"X",(0.,.018),K_SCALE,2.)


def tooth(A,path,x,up,m):
    # 2.5 mm deep trapezoids with lead-in at the tip and nearly upright loaded flanks.
    profile = [(-1.07,0),(1.07,0),(.97,2.15),(.72,2.5),(-.72,2.5),(-.97,2.15)]
    if not up:
        profile = [(v*.968,2.57-z) for v,z in profile]
    pts=[dims((x+u,y,-16+z)) for u,z in profile for y in (-2.3,2.3)]
    h=A.hull(path,pts,m["metal"])
    A.make_collider(h,m["slide"],.000055)
    # Keep the bearing lands planar at this pitch. Convex cooking alone rounds
    # these millimetre-scale edges enough to introduce perceptible backlash.
    box(A,path+"Flank",(x,0,-14.72),(1.975,4.55,1.15),m["metal"],m["slide"])


def add_transfer_guide(A, sp, m):
    # The hidden spacer sets BOTH the gauge stop and the centre of the forked guide.
    h = sp["guide_lift_mm"]
    guide = ROOT + "/Driver/Transfer"
    A.xform(guide, dims((-108, 52, 0)))
    for name, low, high in (("Lower", -21, h-1.55), ("Upper", h+1.55, 22)):
        box(A, guide+"/"+name, (0,0,(low+high)/2), (6,7,high-low), m["metal"], m["slide"])
    box(A, guide+"/Spine", (0,4.5,.5), (6,2,43), m["navy"], m["pm"])
    box(A, guide+"/Foot", (0,0,-22.5), (11,17,4), m["navy"], m["pm"])
    # A spring gauge on the same shim can be bottomed outside the transfer path.
    o = wp(sp["datum"], (-108,72,0))
    rest = sp["gauge_rest_mm"]
    g = body(A, "gauge", wp(o,(0,0,rest)), .035, .000015)
    box(A, g+"/Button", (0,0,9.7), (15,14,2), m["teal"], m["pm"])
    # Slender comparator spindle enters the base throughout its travel.
    A.prism(g+"/Stem",dims((0,0,-12)),.000325,.043,m["metal"],16,axis="Z")
    box(A, g+"/Index", (0,7,9.7), (12,.4,.6), m["white"])
    box(A, ROOT+"/Driver/GaugeBase", (-108,72,-13), (19,18,18), m["navy"], m["pm"])
    # The transfer comparator reproduces the shim as travel, from its own
    # adjustable return stop. A single absolute index reading is insufficient.
    slide(A,"gauge",None,o,"Z",((rest-h)*.001,rest*.001),260.,4.,6.,(rest+2)*.001)
    mark = A.curve(g+"/BentIndex", [dims((-5,7.4,10.3)), dims((0,7.4,8.5)),
                                     dims((5,7.4,9.4))], .00055, m["orange"])
    UsdGeom.Imageable(mark).MakeInvisible()
    box(A,ROOT+"/Driver/GaugeRule",(-118,78.7,14.5),(4,1,42),m["navy"])
    for i in range(12,36):
        box(A,ROOT+f"/Driver/GaugeTick{i}",(-118,79.3,i),
            (3.5 if i%5==0 else 2, .2, .2), m["white"])
    # Flexible dust curtains cover the two mouths of the guide and admit the tongue.
    for i, x in enumerate((-3.1,3.1)):
        box(A,guide+f"/Wiper{i}",(x,0,.5),(.2,7,43),m["black"])

    # The inner dust lip yields where the tongue projects from the moving well.
    box(A,guide+"/InnerWiper",(0,-3.55,.5),(6,.2,43),m["black"])
    box(A, ROOT+"/Driver/GaugeFoot", (-108,59,-23), (18,41,5), m["navy"], m["pm"])


def add_drive(A,sp,m):
    o=sp["datum"]
    add_transfer_guide(A,sp,m)
    x0=sp["initial_car"]*1000.
    C=body(A,"carriage",wp(o,(x0,0,0)),.24,.00014)
    box(A,C+"/Heel",(-10,15,-7.5),(16,54,4),m["navy"],m["pm"])
    box(A,C+"/Face",(-2,0,-.25),(4,6,15),m["teal"],m["slide"])
    slide(A,"carriage",None,o,"X",(-.14,-.018),0.,240.,.38)
    N=body(A,"nut",wp(o,(x0-12,38,3.3)),.075,.000018)
    box(A,N+"/Spindle",(0,0,-1.8),(5.2,4.3,21),m["amber"],m["grip"])
    box(A,N+"/Cap",(0,0,9.6),(9.4,4.3,2.2),m["amber"],m["grip"])
    box(A,N+"/Sole",(0,0,-12.45),(9,4.6,2),m["metal"],m["slide"])
    tooth(A,N+"/HalfNut",0,False,m)
    slide(A,"nut","carriage",(-.012,.038,0.),"Z",(-.00008,.0107),410.,3.,4.2,-.004)
    # The thin stainless guide tongue projects through a slot in the outer well wall.
    box(A,N+"/TongueRoot",(0,3,0),(1.6,2,1.2),m["metal"],m["slide"])
    box(A,N+"/Tongue",(0,10,0),(2.4,12,1.2),m["metal"],m["slide"])
    box(A,N+"/Index",(0,0,9.7),(8,4.54,.6),m["white"])
    crease = A.curve(N+"/Fold", [dims((-1,11,.65)),dims((0,12,.65)),dims((1,11,.65))], .0004,m["orange"])
    UsdGeom.Imageable(crease).MakeInvisible()
    for s in (-1,1):
        top=10.65 if s<0 else 12.9
        if s<0:
            box(A,C+"/ReleaseWallNear",(-12,33.5,(top-2)/2),(26,3,top+2),m["navy"],m["pm"])
        else:
            for end in (-1,1):
                box(A,C+f"/ReleaseWallFar{int(end>0)}",(-12+end*7.5,42.5,(top-2)/2),
                    (11,3,top+2),m["navy"],m["pm"])
        box(A,C+f"/ReleaseEnd{int(s>0)}",(-12+s*12,38,4.2),(2,6,14),m["teal"],m["pm"])
    box(A,C+"/Witness",(-12,33.5,10.69),(8,3,.12),m["white"])
    box(A,C+"/LiftRule",(-19,33.5,15.7),(3,1,12),m["navy"])
    for i in range(11):
        box(A,C+f"/LiftTick{i}",(-19,33.5,9.7+i),(2.8 if i%5==0 else 1.6,1.3,.2),m["white"])
    phase=sp["phase"]*1000.
    rack=body(A,"rack",wp(o,(phase,38,0)),.20,.00015)
    box(A,rack+"/Spine",(-103,0,-18),(132,6,4),m["metal"],m["slide"])
    for i in range(32):
        tooth(A,rack+f"/Land{i}",-164+4*i,True,m)
    slide(A,"rack",None,wp(o,(phase,38,0)),"X",(-.028,.065),K_MOTOR,28.,27.)
    # Opaque screw tunnel conceals the axial phase. Its roof has a slot for the half-nut.
    for s in (-1,1):
        box(A,ROOT+f"/Driver/RackRail{int(s>0)}",(-86,38+s*5.4,-13.1),(164,4.3,6),
            m["case"],m["slide"])
    # Flexible dust lips cover the teeth while admitting the moving release spindle.
    box(A,ROOT+"/Driver/DustSeal",(-86,38,-11.1),(164,7,.75),m["black"])
    for name,sgn in (("catch_near",-1),("catch_far",1)):
        G=body(A,name,wp(o,(x0,0,0)),.045,.000015)
        box(A,G+"/Tip",(4.68,sgn*14.15,0),(3.22,6.3,12),m["white"],m["slide"])
        box(A,G+"/Side",(0,sgn*17.7,-4),(11,3,4),m["blue"],m["slide"])
        box(A,G+"/Tab",(-7.1,sgn*17.7,1),(3.4,3,12),m["amber"],m["pm"])
        # Each tab lives below its own overhanging rim. Two open tracks flank the pusher.
        for s in (-1,1):
            box(A,C+f"/Guard{name}{s+1}",(-7.1+s*3.45,sgn*20,6),(3,15,15),m["navy"],m["pm"])
        for edge,width in ((9.8,3.),(32.6,3.)):
            box(A,C+f"/Rim{name}{int(edge)}",(-7.1,sgn*edge,6),(8.9,width,15),m["navy"],m["pm"])
        lim=sorted((0.,sgn*.006))
        slide(A,name,"carriage",(0.,0.,0.),"Y",lim,900.,5.)
    J=wp(o,(-38,-40,-13))
    R=body(A,"rocker",J,.060,.000015)
    box(A,R+"/Paddle",(0,0,3),(36,12,4),m["teal"],m["pm"])
    for sign in [-1,1]:
        box(A,R+f"/Key{sign+1}",(sign*13,0,5.45),(8,9,1),m["amber" if sign>0 else "white"],m["pm"])
        box(A,R+f"/Dash{sign+1}",(sign*13,0,5.99),(5,.8,.12),m["navy"])
        if sign>0:
            box(A,R+"/Plus",(13,0,6.00),(.8,5,.12),m["navy"])
        box(A,ROOT+f"/Driver/Legend{sign+1}",(-38+sign*13,-49,-24),(7,1,.3),m["white"])
    # The paddle underside is 1 mm above its pivot at neutral. At the end
    # of overtravel it bears on the outer top edge of the switch plunger.
    for sign, end, make in zip((1,-1), ("Forward","Reverse"), sp["switch_make_deg"]):
        angle = math.radians(make + ROCKER_OVERTRAVEL_DEG)
        top = -13 + (1 - 13.7*math.sin(angle))/math.cos(angle)
        box(A, ROOT+"/Driver/SwitchStop"+end, (-38+sign*13,-40,(top-24.5)/2),
            (1.4,5,top+24.5), m["black"], m["slide"])
    # An opaque flexible boot encloses the two adjustable plungers.
    for side in (-1,1):
        box(A,R+f"/BootSide{int(side>0)}",(0,side*5.6,-4),(36,.8,10),m["black"])
        box(A,R+f"/BootEnd{int(side>0)}",(side*17.6,0,-4),(.8,11,10),m["black"])
    box(A,ROOT+"/Driver/KeyPilotBase",(-10,-44,-23.3),(8,6,3),m["black"])
    green = A.mat("SwitchContact", (.12,.9,.18), .25, emissive=(.6,5.,.8))
    box(A,ROOT+"/Driver/KeyPilot",(-10,-44,-21.7),(5,4,.6),green)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(ROOT+"/Driver/KeyPilot")).MakeInvisible()
    flag=A.curve(R+"/SwitchCrack",[dims((x,-6.1,z)) for x,z in ((-6,4),(-3,2),(-1,3),(2,1),(5,4))],
                 .0006,m["orange"])
    UsdGeom.Imageable(flag).MakeInvisible()
    hinge(A,"rocker",None,J,"Y",17.,.006,.0006)
    return {"axis":"X","pitch_m":PITCH}


def build_scene(A,spec,backdrop=True):
    m=materials(A)
    A.box(ROOT+"/FloorSlab",(.3,0,-.005),(6,6,.01),m["case"])
    A.collider_box(ROOT+"/Ground",(0,0,-.025),(20,20,.05),m["pm"])
    add_bench(A,spec)
    S.add_station(A,spec)
    add_saddle(A,spec,m)
    add_syringe(A,spec,m)
    return add_drive(A,spec,m)


def coords(env):
    return {n: env.part_state(n) for n in PARTS}


def axes(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def readings(sp,parts):
    p={n:np.asarray(v["pos"]) for n,v in parts.items()}
    o=np.array(sp["datum"])
    B=axes(parts["barrel"]["quat_wxyz"])
    ears=[(p["barrel"]+B @ np.array([0,s*.0165,-.008])-o)*1000 for s in (-1,1)]
    car=(p["carriage"]-o)*1000
    plate=axes(parts["plate"]["quat_wxyz"])
    tips=[]
    gaps=[]
    det=[]
    for name,s in (("catch_near",-1),("catch_far",1)):
        edge=p["plate"]+plate @ np.array([.0015,s*.0145,0])
        inner=p[name]+np.array([.00307,s*.011,0])
        radial=s*(edge[1]-inner[1])
        plate_half_height=abs(plate[2,2])*.007
        vertical=min(edge[2]+plate_half_height,inner[2]+.006)-max(edge[2]-plate_half_height,inner[2]-.006)
        tips.append(round(float(min(radial,vertical)*1000),3))
        gaps.append(round(float((inner[0]-edge[0])*1000),3))
        det.append(round(float(s*(p[name][1]-p["carriage"][1])*1000),3))
    # Allow a tenth of a millimetre at the visible floor edges. The separate
    # height check still rejects an ear perched on either ledge.
    return {"ear_mm":[round(float(v[2]+8),3) for v in ears],
            "groove":all(abs(v[0])<=1.775+.1 and abs(v[1]-s*16.5)<=4.5+.1 for v,s in zip(ears,(-1,1))),
            "clamp_mm":round(float((p["clamp"][2]-o[2])*1000),3),
            "car_mm":round(float(car[0]),3),
            "proud_mm":round(float((p["nut"][2]-p["carriage"][2])*1000),3),
            "rack_mm":round(float((p["rack"][0]-o[0]-sp["phase"])*1000),3),
            "overlap_mm":tips,"pocket_gap_mm":gaps,"catch_mm":det,
            "plate_gap_mm":round(float((p["plate"][0]-p["carriage"][0])*1000-1.5),3),
            "plunger_mm":round(float((B.T @ (p["plunger"]-p["barrel"]))[0]*1000),4),
            "scale_N":round(max(0.,float((B.T @ (p["spring"]-p["barrel"]))[0]))*K_SCALE,3),
            "rocker_deg":round(math.degrees(math.asin(-axes(parts["rocker"]["quat_wxyz"])[2,0])),3)}


def name_of(path):
    for k in ("LedgeNear","LedgeFar"):
        if "/"+k in path: return k
    if "/Transfer/UpperCol" in path or "/Transfer/LowerCol" in path: return "guide_lip"
    if "/Driver/SwitchStop" in path: return "switch_stop"
    if "/Bench/" in path: return "bench"
    if "/Driver" in path: return "housing"
    if "/Tray/" in path: return "tray_"+path.rsplit("/",1)[1]
    return None


def drive_target(env,name,target):
    drv=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+name),"linear")
    drv.GetTargetPositionAttr().Set(float(target))


def setup_state(env):
    if not hasattr(env,"_driver"):
        env._driver={"clamped":False,"open":[False,False],"alarm":False,"inhibit":False,
                     "key":0,"since":0.,"goal":0.,"target":0.,"seal_anchor":0.,"t":-1.,"command":0,
                     "last_advance":-1.,"forward_drive":False,
                     "ear_crack":False,"rolled":False,"folded":False,"tab_broken":False,
                     "crazed":False,"gauge_bent":False,"wall_impulse":np.zeros((2,3)),
                     "switch_broken":False,"history":[[] for _ in range(10)],"med":[0.]*10}
    return env._driver


def on_contact_wants(a, b):
    return a == "barrel" and b.startswith(("tool:", "robot:"))


def on_contact(env, a, b, points, friction=()):
    # Both printed fingers share a recorder name. Resolve their contacts on
    # the opposite clear panels before summing, in the moving tube frame.
    st = setup_state(env)
    p, q = env.parts["barrel"].get_world_pose()
    rotation = axes(q).T
    for point, impulse in points:
        x, y, z = rotation @ (np.asarray(point) - p)
        if .003 <= x <= .067 and abs(y) >= .004 and y*y + z*z >= .0088**2:
            local = rotation @ impulse
            # The hook reports impulse on collider0 even when names are sorted.
            # A normal reaction at the external wall points into the barrel.
            if y*local[1] + z*local[2] > 0:
                local = -local
            st["wall_impulse"][int(y > 0)] += local


def loads(env,r,st,gauge_z):
    # The recorder stores the push on the first body in the sorted pair.
    def component(key,axis):
        tick=env.contact_tick.get(key,{})
        return tick.get("net",(0.,0.,0.))[axis]/8
    forces=[max(0.,-component(n+"|barrel",2)) for n in ("LedgeNear","LedgeFar")]
    forces += [max(0.,component("nut|rack",2)) if r["proud_mm"]>.35 else 0.,
               component("nut|rack",0)]
    # One contact pair for the tongue and lips. Each loaded catch is a separate
    # rigid body, so opposing jaw forces add even when wrist force cancels out.
    tongue = env.contact_tick.get("guide_lip|nut", {})
    forces.append(math.hypot(*tongue.get("net",(0.,0.,0.)))/8)
    tabs = [0.,0.]
    for key, tick in env.contact_tick.items():
        a,b = key.split("|")
        if a in ("catch_near","catch_far") and b.startswith(("tool:","robot:")):
            tabs[int(a=="catch_far")] += math.hypot(*tick.get("net",(0.,0.,0.)))/8
    forces.append(sum(tabs))
    # A contact recorded before a forward command cannot be motor thrust
    # from that stroke. Keep its raw axial reading for the commissioning log.
    forces.append(forces[3] if st["forward_drive"] else 0.)
    forces.append(sum(np.linalg.norm(v) for v in st["wall_impulse"]) * 30.)
    st["wall_impulse"].fill(0.)
    # Only axial hand pressure on the gauge at its mechanical stop can
    # buckle its stem. Free travel, spring return and idle rest do not count.
    stop_z = env.spec["datum"][2] + (env.spec["gauge_rest_mm"]-env.spec["guide_lift_mm"])*.001
    bottomed = gauge_z <= stop_z+.00012
    gauge_push = sum(max(0.,-component(key,2)) for key in env.contact_tick
                     if key.startswith(("gauge|tool:", "gauge|robot:")))
    forces.append(gauge_push if bottomed else 0.)
    # Net vertical reaction on the paddle from the loaded plunger at its
    # travel stop. The two stops cannot contact the paddle at the same tilt.
    forces.append(max(0.,component("rocker|switch_stop",2)))
    for i,(hist,f) in enumerate(zip(st["history"],forces)):
        hist.append(f)
        del hist[:-3]
        st["med"][i]=round(median(hist),3) if len(hist)==3 else 0.
    if not st["switch_broken"] and st["med"][9]>ROCKER_STOP_LIMIT_N:
        st["switch_broken"]=True
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["rocker"]+"/SwitchCrack")).MakeVisible()
        env.event("rocker_switch_cracked",load_N=st["med"][9],rocker_deg=r["rocker_deg"])
    if not st["crazed"] and st["med"][7]>18.:
        st["crazed"]=True
        for tag in ("Near","Far"):
            UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["barrel"]+"/Craze"+tag)).MakeVisible()
        env.event("barrel_crazed",load_N=st["med"][7])
    if not st["gauge_bent"] and st["med"][8]>12.:
        st["gauge_bent"]=True
        joint = UsdPhysics.PrismaticJoint(env.stage.GetPrimAtPath(MECH+"gauge"))
        joint.GetUpperLimitAttr().Set(joint.GetLowerLimitAttr().Get()+.0001)
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["gauge"]+"/BentIndex")).MakeVisible()
        env.event("gauge_stem_buckled",load_N=st["med"][8])
    if not st["folded"] and st["med"][4]>7.5:
        st["folded"]=True
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["nut"]+"/Fold")).MakeVisible()
        # A folded tongue fouls the well before the half-nut reaches flush.
        UsdPhysics.PrismaticJoint(env.stage.GetPrimAtPath(MECH+"nut")).GetLowerLimitAttr().Set(.0009)
        env.event("guide_tongue_folded",load_N=st["med"][4])
    if not st["tab_broken"] and st["med"][5]>12.:
        st["tab_broken"]=True
        name="catch_far" if tabs[1]>tabs[0] else "catch_near"
        # A snapped return link leaves the selected catch in the open detent.
        j=UsdPhysics.PrismaticJoint(env.stage.GetPrimAtPath(MECH+name))
        if name=="catch_far": j.GetLowerLimitAttr().Set(.0058)
        else: j.GetUpperLimitAttr().Set(-.0058)
        env.event("catch_link_broken",catch=name,load_N=st["med"][5])
    if not st["ear_crack"] and max(st["med"][:2])>16.:
        st["ear_crack"]=True
        tag="Near" if st["med"][0]>=st["med"][1] else "Far"
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["barrel"]+"/Crack"+tag)).MakeVisible()
        env.event("ear_cracked",ear=tag,load_N=max(st["med"][:2]))
    if not st["rolled"] and st["med"][2]>12.:
        st["rolled"]=True
        # A burred tip can no longer reach the bottom of the tooth space.
        UsdPhysics.PrismaticJoint(env.stage.GetPrimAtPath(MECH+"nut")).GetLowerLimitAttr().Set(.0009)
        env.event("nut_rolled",load_N=st["med"][2])


def extra_state(env):
    st=setup_state(env)
    t=float(env.world.current_time)
    parts=coords(env)
    r=readings(env.spec,parts)
    dt=max(0.,min(1/30,t-st["t"]))
    if t!=st["t"]:
        st["t"]=t
        loads(env,r,st,parts["gauge"]["pos"][2])
        # The seal sticks elastically over 0.15 mm. Beyond that it slides at
        # 1.65 N. Retaining its anchor in the dead band also holds a stopped rod.
        stroke=r["plunger_mm"]*.001
        anchor=float(np.clip(st["seal_anchor"],stroke-.00015,stroke+.00015))
        if anchor!=st["seal_anchor"]:
            st["seal_anchor"]=anchor
            drive_target(env,"plunger",anchor)
        closed=r["clamp_mm"]<9.
        if closed!=st["clamped"]:
            st["clamped"]=closed
            drive_target(env,"clamp",-.004 if closed else .018)
        for i,(name,s) in enumerate((("catch_near",-1),("catch_far",1))):
            opened=r["catch_mm"][i]>3.
            if opened!=st["open"][i]:
                st["open"][i]=opened
                drive_target(env,name,s*.006 if opened else 0.)
        forward,reverse=env.spec["switch_make_deg"]
        # Snap-action differential travel keeps the contact made during a hold.
        if st["key"]>0: forward-=.6
        if st["key"]<0: reverse-=.6
        key=1 if r["rocker_deg"]>=forward else -1 if r["rocker_deg"]<=-reverse else 0
        if st["switch_broken"]: key=0
        if key!=st["key"]:
            pilot=UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Driver/KeyPilot"))
            if key: pilot.MakeVisible()
            else: pilot.MakeInvisible()
            st["since"]=t
            st["key"]=key
            if key<0:
                st["history"][6].clear()
                if st["inhibit"]:
                    st["alarm"]=st["inhibit"]=False
                    UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Driver/AlarmOn")).MakeInvisible()
            if key and not st["inhibit"]:
                st["command"]+=key
                st["goal"]+=key*.001
                env.event("jog",direction=key,command=st["command"])
        if key and t-st["since"]>HOLD_DELAY_S and not st["inhibit"]:
            st["goal"]+=key*.0020*dt
        st["goal"]=float(np.clip(st["goal"],-.027,.063))
        if st["forward_drive"] and key>=0 and st["goal"]>=st["target"] and st["med"][6]>=16 and not st["inhibit"]:
            st["alarm"]=True
            st["inhibit"]=True
            st["goal"]=st["target"]
            env.event("load_trip",scale_N=r["scale_N"])
            lamp=env.stage.GetPrimAtPath(ROOT+"/Driver/AlarmOn")
            if lamp: UsdGeom.Imageable(lamp).MakeVisible()
        target=st["target"]+float(np.clip(st["goal"]-st["target"],-.003*dt,.003*dt))
        if abs(target-st["target"])>1e-10:
            if target>st["target"]: st["last_advance"]=t
            st["target"]=target
            drive_target(env,"rack",target)
        # The next physics interval can load a held drive, or a released tap
        # whose last forward step still lies inside the load window.
        st["forward_drive"]=(not st["inhibit"] and key>=0 and st["goal"]>=target
                             and (key>0 or t-st["last_advance"]<.1))
    return dict(r,ear_load_N=list(st["med"][:2]),crest_load_N=st["med"][2],axial_N=st["med"][3],
                guide_load_N=st["med"][4],tab_load_N=st["med"][5],
                wall_load_N=st["med"][7],gauge_load_N=st["med"][8],crazed=st["crazed"],gauge_bent=st["gauge_bent"],
                rocker_stop_N=st["med"][9],switch_broken=st["switch_broken"],
                folded=st["folded"],tab_broken=st["tab_broken"],
                cracked=st["ear_crack"],rolled=st["rolled"],alarm=st["alarm"],tripped=st["inhibit"],
                jog=st["key"],target_mm=round(st["target"]*1000,4),jog_count=st["command"],
                clamp_closed=st["clamped"],detents_open=list(st["open"]))


def privileged_observation(env):
    parts=coords(env)
    r=readings(env.spec,parts)
    o=env.spec["datum"]
    obs={n:{"pos":v["pos"],"quat_wxyz":v["quat_wxyz"]} for n,v in parts.items()
         if n not in ("rack","spring")}
    return {"objects":obs,
            "fixtures":{"groove_xyz":wp(o,(0,0,-8)), "collar_from_barrel_m":[-.0048,0,.0003],
                        "clamp_pad_from_clamp_m":[.009,.024,.0096],
                        "release_from_carriage_m":[-.012,.038,.0096],"release_window_y_m":.006,
                        "approach_x":[o[0]-.069,o[0]-.059],
                        "catch_tabs_from_carriage_m":[[-.0071,-.0177,.006],[-.0071,.0177,.006]],
                        "rocker_pivot_xyz":wp(o,(-38,-40,-13)),
                        "ear_mm":r["ear_mm"],"proud_mm":r["proud_mm"],"catch_mm":r["catch_mm"],
                        "plate_gap_mm":r["plate_gap_mm"],"overlap_mm":r["overlap_mm"],
                        "plunger_mm":r["plunger_mm"],"scale_N":r["scale_N"],
                        "alarm":setup_state(env)["alarm"],"key_pilot":bool(setup_state(env)["key"]),
                        "note":"White flush line under release cap, load pointer on calibrated stem. Amber rocker end advances."}}


def add_lights(A,spec):
    return S.add_rect_lights(A,[("Exam",(.4,-.1,2.8),(1.3,.9),1200.,5400.),
                                ("Key",(.95,-.95,1.8),(.9,.6),550.,5800.),
                                ("Fill",(-.4,1.1,1.9),(.7,.5),360.,4900.)],
                             (.45,.01,.85),dome=(HDRI,310.,110.))


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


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
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]

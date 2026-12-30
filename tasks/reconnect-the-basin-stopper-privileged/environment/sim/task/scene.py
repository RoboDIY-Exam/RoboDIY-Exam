"""Dry washbasin with a captive pop-up waste and a serviceable lift linkage."""
import math
from collections import deque
from statistics import median

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics
from robodiy_sim import author as S

TASK_ID = "reconnect-the-basin-stopper"
TITLE = "Reconnect the stopper of a washbasin"
GOAL = "Reconnect the captive pop-up stopper, prove the rod engagement and cycle the lift handle."
LEVEL = "hard"
ROOT = S.ROOT
J = ROOT + "/Plumbing"
PARTS = {k: ROOT + "/" + k.capitalize() for k in
         ("stopper", "rod", "nut", "handle", "strap", "clip", "inleaf", "outleaf")}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [J + "/"]
BIMANUAL = True
FAST_CONTACTS = IK_SMOOTH = True
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
TOOL_NAMES = {"T00": "stock fingers"}
BT, SEAT, PORT = .8, 1.14, .979
KEEP, WITHDRAW = .022, .026
BALL, REAR, EYE, TIP = .044, .076, .008, -.001
HANDLE_TRAVEL = .0178
THREAD_END = 50.
PACKING_LIMIT = 8.
FACE_LIMIT = 3.5
PACKING_SCALE = ROOT + "/Vanity/PackingScale"
LEAF_TRAVEL = .003
FOLD_SCALE = ROOT + "/Vanity/FoldScale"
FOLD_LIMIT_MM = .5
LEAF_ANCHOR = np.array([.006, 0., .00085])
GAUGE = ROOT + "/Vanity/ClipGauge"
MAIN_CAM = ((.90, -1.61, 1.62), (.35, .03, 1.00), 28.)
PIP_OFF = (.038, -.16, .13)
PIP_FOCAL = 45.
FOOTER = "Captive slides, pivot, thread, spring leaves and handle friction are declared."
INTRO_LINE = "Dry vanity repair · two arms · three prints · hidden eye"


def make_spec(seed, variant=None):
    rng = np.random.default_rng(38100 + int(seed))
    x, y = .436 + rng.uniform(-.009, .009), .008 + rng.uniform(-.008, .008)
    eye_lift = round(rng.uniform(.002,.008),5)
    clock = float(rng.choice([0.,180.]) + rng.uniform(-3.,3.))
    form = rng.integers(3)
    packing = round(36.-rng.uniform(0.,28.),2)
    return {"seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT,
            "robot_base": [0., -.32, .812], "clear_top_z": 1.21,
            "arms": {a: {"base": [0., s*.32, .812], "station_key": k} for a,s,k in
                     [("right", -1, "station"), ("left", 1, "station_left")]},
            **{k: {"center_xy": [-.05, s*.92], "top_z": 1.10, "opening": [.25,.15], "depth": .27}
               for k,s in [("station",-1),("station_left",1)]},
            "xy": [round(x,5),round(y,5)], "eye_lift": eye_lift, "clock": clock,
            "packing_touch_deg": packing,
            "leaf_guide_deg": float((18.,28.,46.)[form] + rng.uniform(-1.,1.)),
            "hidden": ["eye_lift", "clock", "packing_touch_deg", "leaf_guide_deg"]}


def handle_bottom(sp):
    # Five holes can service several different tail lengths with the same
    # exposed strap height. Only the fractional pitch needs fine adjustment.
    rise = (sp["eye_lift"]+.00022)*REAR/(BALL-EYE)
    adjust = round(((rise-.010)%.004)/.00025)*.00025
    return PORT+.010+adjust-HANDLE_TRAVEL


def leaf_slide(sp):
    angle = math.radians(sp["leaf_guide_deg"])
    return np.array([math.cos(angle), 0., math.sin(angle)])


def workspace(spec):
    return {"x": [-.40,.95], "y": [-1.10,1.10], "z": [.795,1.55]}


def box(A, path, pos, size, mat, pm=None):
    A.box(path, pos, size, mat, .0004)
    if pm is not None:
        A.collider_box(path+"Col", pos, size, pm, .0001)


def cyl(A, path, pos, r, length, mat, pm=None, axis="Z", n=32):
    prim = A.prism(path,pos,r,length,mat,n,axis=axis)
    if pm is not None:
        A.make_collider(prim, pm, .00008)


def annulus(A, path, pos, axis, ri, ro, t, mat, pm, n=32, outer_square=False, skip=()):
    """Convex sectors preserve the working bore even in the thin stamped parts."""
    for k in range(n):
        angle = 2*math.pi*(k+.5)/n
        if any(abs(math.atan2(math.sin(angle-a),math.cos(angle-a))) < b for a,b in skip):
            continue
        pts = []
        for a in (2*math.pi*k/n, 2*math.pi*(k+1)/n):
            c,s = math.cos(a),math.sin(a)
            rr = ro/max(abs(c),abs(s)) if outer_square else ro
            for r in (ri/math.cos(math.pi/n), rr):
                for h in (-t/2,t/2):
                    v = (h,r*c,r*s) if axis=="X" else (r*c,r*s,h)
                    pts.append([p+d for p,d in zip(pos,v)])
        geom = A.hull(path+str(k), pts, mat)
        if pm is not None:
            A.make_collider(geom, pm, .00006)


def drive(j, axis, stiffness, damping, force, target=0.):
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(stiffness)
    d.CreateDampingAttr(damping)
    d.CreateTargetPositionAttr(target)
    d.CreateTargetVelocityAttr(0.)
    d.CreateMaxForceAttr(force)
    return d


def joint(A, name, kind, parent, child, pivot, limits, axis, yaw=0.):
    j = kind.Define(A.stage, J+"/"+name)
    if parent:
        j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,pivot)))
    q = math.radians(yaw)/2
    j.CreateLocalRot0Attr(Gf.Quatf(math.cos(q),0,0,math.sin(q)))
    j.CreateLocalRot1Attr(Gf.Quatf(1,0,0,0))
    j.CreateCollisionEnabledAttr(False)
    if axis:
        j.CreateAxisAttr(axis)
        j.CreateLowerLimitAttr(float(limits[0]))
        j.CreateUpperLimitAttr(float(limits[1]))
    return j


def body(A, path, pos, mass, yaw=0., inertia=1.e-5):
    p = S.rigid(A,path,pos,yaw,mass)
    UsdPhysics.MassAPI(p).CreateDiagonalInertiaAttr(Gf.Vec3f(inertia,inertia,inertia))
    return p


def add_vanity(A, sp, m, pm):
    x,y = sp["xy"]
    P=ROOT+"/Vanity"
    box(A,P+"/Plinth",(.375,.025,BT-.036),(1.19,1.62,.072),m["oak"],pm)
    box(A,P+"/Back",(x+.075,y+.154,.975),(.43,.012,.35),m["oak"],pm)
    box(A,P+"/Side",(x-.133,y+.04,.975),(.012,.225,.35),m["oak"],pm)
    box(A,P+"/HingeSide",(x+.286,y+.01,.975),(.012,.26,.35),m["oak"],pm)
    for z in (.90,1.065):
        cyl(A,P+"/Hinge"+str(int(z*1000)),(x+.291,y-.123,z),.004,.026,m["brass"])
    box(A,P+"/Door",(x+.386,y-.125,.975),(.190,.012,.35),m["mint"],pm)
    box(A,P+"/DoorPull",(x+.446,y-.136,1.075),(.040,.014,.008),m["steel"],pm)
    # Four pieces of countertop surround the recessed vitreous bowl.
    for nm, dx,dy,sx,sy in [("Left",-.120,0,.032,.257),("Right",.211,0,.150,.257),("HandleRear",.120,.081,.032,.096),("HandleFront",.120,-.081,.032,.096),
                             ("Rear",0,.124,.208,.04),("Front",0,-.118,.208,.028)]:
        box(A,P+"/"+nm,(x+dx,y+dy,SEAT+.034),(sx,sy,.013),m["mint"],pm)
    annulus(A,P+"/Deck",(x,y,SEAT+.036),"Z",.103,.105,.009,m["mint"],pm,n=32,outer_square=True)
    annulus(A,P+"/LiftGuide",(x+BALL+REAR,y,SEAT+.039),"Z",.004,.017,.008,m["steel"],pm)
    for k in range(36):
        angles=[2*math.pi*i/36 for i in (k,k+1)]
        pts=[]
        for a in angles:
            for r,dz in [(.030,.002),(.054,.006),(.104,.034),(.104,.043),(.054,.015),(.030,.009)]:
                pts.append((x+r*math.cos(a),y+r*math.sin(a),SEAT+dz))
        A.make_collider(A.hull(P+"/Bowl"+str(k),pts,m["china"]),pm,.00015)
    annulus(A,P+"/Seat",(x,y,SEAT-.002),"Z",.017,.031,.004,m["steel"],pm)
    annulus(A,P+"/Well",(x,y,SEAT+.004),"Z",.030,.032,.008,m["china"],pm)
    # Opaque drain shell, offset overflow baffle and lateral guide cover all views of the web.
    annulus(A,P+"/UpperDrain",(x,y,(SEAT+PORT+.009)/2),"Z",.018,.021,SEAT-PORT-.009,m["pipe"],pm,n=24)
    annulus(A,P+"/PortWall",(x,y,PORT),"Z",.018,.021,.018,m["pipe"],pm,n=24,skip=[(0,.40)])
    annulus(A,P+"/LowerDrain",(x,y,PORT-.0195),"Z",.018,.021,.021,m["pipe"],pm,n=24)
    annulus(A,P+"/Boss",(x+.018,y,PORT),"X",.0087,.012,.007,m["pipe"],None,outer_square=True)
    cyl(A,P+"/Bottom",(x,y,PORT-.027),.021,.020,m["pipe"],pm)
    for k in range(2):
        annulus(A,P+"/Baffle"+str(k),(x,y,PORT+.047+k*.012),"Z",.005,.019,.004,m["pipe"],pm)
    annulus(A,P+"/SideGuide",(x+.0265,y,PORT),"X",.0087,.011,.024,m["pipe"],pm)
    cyl(A,P+"/Tailpipe",(x,y,(BT+PORT-.038)/2),.014,PORT-.038-BT,m["pipe"],pm)
    # Faucets, lift guide and witness marks.
    cyl(A,P+"/Escutcheon",(x+.014,y+.095,SEAT+.046),.018,.009,m["steel"])
    cyl(A,P+"/Tap",(x+.014,y+.095,SEAT+.070),.009,.047,m["steel"])
    cyl(A,P+"/Spout",(x+.014,y+.070,SEAT+.091),.008,.056,m["steel"],axis="Y")
    cyl(A,P+"/Aerator",(x+.014,y+.045,SEAT+.086),.008,.011,m["steel"])
    box(A,P+"/LevelMark",(x+.091,y+.010,PORT),(.025,.002,.0015),m["red"])
    # Magnified mechanical telltale on the split follower. It reads zero
    # throughout the free travel, irrespective of the packing stack fitted.
    zero, gy, gz = x+BALL, y+.023, PORT+.028
    box(A,PACKING_SCALE+"/Plate",(zero+.010,gy,gz),(.029,.003,.011),m["pipe"])
    for start,end,col in [(0,1,"steel"),(1,5,"mint"),(5,8,"brass"),(8,10,"red")]:
        box(A,PACKING_SCALE+"/Band"+str(start),
            (zero+.001*(start+end),gy-.002,gz),(.002*(end-start),.001,.006),m[col])
    for k in range(11):
        box(A,PACKING_SCALE+"/Tick"+str(k),(zero+.002*k,gy-.0026,gz+.003),
            (.00035,.0004,.002),m["china"])
    A.xform(PACKING_SCALE+"/Follower",(zero,gy-.003,gz-.002))
    box(A,PACKING_SCALE+"/Follower/Index",(0,0,0),(.0008,.001,.007),m["china"])
    # Cabinet squeeze gauge. Both pointers are visual instruments, clear of the work.
    gx, gy, gz = x+.143, y+.039, PORT+.025
    box(A,GAUGE+"/Bracket",(gx,(gy+y+.15)/2,gz),(.006,y+.15-gy,.004),m["steel"])
    box(A,GAUGE+"/Case",(gx,gy,gz),(.047,.003,.015),m["pipe"])
    # Two millimetres of scale per newton, up to 20 N. The amber band starts at 10 N.
    zero = gx-.020
    bands = {}
    for name,start,end,colour in [("Safe",0,10,(.07,.55,.16)),("Caution",10,18,(1.,.52,.015)),
                                  ("High",18,20,(.95,.06,.025))]:
        bands[name] = A.mat("gauge"+name,colour,emissive=colour)
        box(A,GAUGE+"/"+name,(zero+.001*(start+end),gy-.002,gz),(.002*(end-start),.001,.006),
            bands[name])
    for name,height,colour in [("Now",-.003,(1.,1.,1.)),("Peak",.004,(.95,.70,.24))]:
        root = GAUGE+"/"+name
        A.xform(root,(zero,gy-.003,gz+height))
        box(A,root+"/Index",(0,0,0),(.0015,.001,.006),A.mat("gauge"+name,colour,emissive=colour))
    # Differential indicator. Its two pickups travel with the punched lands,
    # so tilting or raising the complete clip does not change the reading.
    fx, fy, fz = gx, gy, gz+.018
    box(A,FOLD_SCALE+"/Plate",(fx,fy,fz),(.045,.003,.014),m["pipe"])
    for name,start,end,colour in [("Free",-2.,-.3,m["steel"]),("Level",-.3,.3,bands["Safe"]),
                                  ("Caution",.3,.5,bands["Caution"]),
                                  ("Over",.5,1.,bands["High"])]:
        box(A,FOLD_SCALE+"/"+name,(fx+.006*(start+end),fy-.002,fz),
            (.012*(end-start),.001,.007),colour)
    for i in range(-10,6):
        box(A,FOLD_SCALE+"/Tick"+str(i+10),(fx+.0024*i,fy-.0026,fz+.004),
            (.0003,.0005,.0025),m["china"])
    A.xform(FOLD_SCALE+"/Pointer",(fx-.0204,fy-.003,fz-.002))
    box(A,FOLD_SCALE+"/Pointer/Index",(0,0,0),(.0007,.001,.007),m["china"])
    # Collar access: opposite sides of the slot leave room for a narrow fork.
    for side in (-1,1):
        pts=[]
        for dx in (.0085,.058):
            for dy in (-.012,-.009):
                mid=PORT-dy*math.tan(math.radians(15))
                for d in (.00415,.014):
                    pts.append((x+BALL+dx,y+dy,mid+side*d))
        A.make_collider(A.hull(P+"/Slot"+str(side+1),pts,m["pipe"]),pm,.00012)
    box(A,P+"/KeeperScale",(x+.033,y,SEAT+.014),(.003,.003,.023),m["steel"])
    for h in (0,KEEP):
        box(A,P+"/KeeperMark"+str(int(h*1000)),(x+.031,y,SEAT+h+.005),(.005,.002,.0008),m["red"])


def add_stopper(A, sp, m, slick):
    x,y=sp["xy"]
    p=PARTS["stopper"]
    body(A,p,(x,y,SEAT),.046)
    cyl(A,p+"/Gasket",(0,0,.0016),.0178,.0032,m["rubber"],slick)
    cyl(A,p+"/RolledRim",(0,0,.005),.0215,.004,m["steel"],A.pmat("rim",.65,.52),n=96)
    cyl(A,p+"/Stem",(0,0,(PORT-SEAT+.017)/2),.003,SEAT-PORT-.017,m["pipe"],slick)
    # Body has no initial yaw. Only the tail, concealed below both baffles, is clocked.
    root=p+"/Tail"
    A.xform(root,(0.,0.,0.),sp["clock"])
    ez=PORT-SEAT-sp["eye_lift"]
    annulus(A,root+"/Eye",(EYE,0,ez),"X",.0029,.0052,.002,m["rubber"],slick,n=32,outer_square=True)
    box(A,root+"/Web",(EYE,0,(ez+.0052+PORT-SEAT+.020)/2),
        (.002,.0104,PORT-SEAT+.020-ez-.0052),m["rubber"],slick)
    box(A,root+"/Shoulder",(0,0,PORT-SEAT+.019),(.018,.008,.003),m["rubber"],slick)
    # The moulded return rib is blind. With the eye on the far side this
    # solid face stops the nose until it passes beneath the shorter rib.
    bottom=ez+.0027
    top=PORT-SEAT+.019
    box(A,root+"/ReturnRib",(-EYE,0,(bottom+top)/2),(.002,.009,top-bottom),m["rubber"],slick)
    j=joint(A,"Keeper",UsdPhysics.Joint,None,p,(x,y,SEAT),(),None)
    for ax in ("transX","transY","rotX","rotY","transZ"):
        lim=UsdPhysics.LimitAPI.Apply(j.GetPrim(),ax)
        lim.CreateLowAttr(0. if ax=="transZ" else 1.)
        lim.CreateHighAttr(KEEP if ax=="transZ" else -1.)
    drive(j,"rotZ",0.,.035,.012)


def add_pivot(A,sp,m,slick):
    x,y=sp["xy"]
    socket=np.array([x+BALL,y,PORT])
    slider=J+"/Carriage"
    body(A,slider,socket,.10)
    annulus(A,slider+"/Boot",(-.0175,0,0),"X",.0115,.0125,.035,m["rubber"],None,n=20)
    j=joint(A,"Insertion",UsdPhysics.PrismaticJoint,None,slider,socket,(0.,WITHDRAW),"X")
    drive(j,"linear",0.,1200.,.65)
    p=PARTS["rod"]
    start=socket.copy()
    start[0]+=WITHDRAW
    # Both slide anchors start at service withdrawal, joint displacement measured from the socket.
    A.stage.GetPrimAtPath(slider).GetAttribute("xformOp:translate").Set(Gf.Vec3d(*start))
    bearing=body(A,p,start,.075,inertia=.00010)
    UsdPhysics.MassAPI(bearing).CreateCenterOfMassAttr(Gf.Vec3f(0,0,0))
    lead=.0016
    cyl(A,p+"/Probe",((TIP+lead-BALL)/2,0,0),.0025,BALL-TIP-lead,m["steel"],slick,axis="X")
    nose=A.prism(p+"/Nose",(TIP-BALL+lead/2,0,0),.0012,lead,m["steel"],32,axis="X",r_top=.0025)
    A.make_collider(nose,slick,.00006)
    # Flexible packing follows the rod into the opaque overlapping boot.
    # Its undeformed surface is visual, the ball and metal side guide collide.
    annulus(A,p+"/Packing",(-.007,0,0),"X",.00248,.013,.002,m["rubber"],None,n=24)
    sphere=UsdGeom.Sphere.Define(A.stage,p+"/Ball")
    sphere.CreateRadiusAttr(.0054)
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(sphere.GetPrim()).Bind(m["brass"])
    A.make_collider(sphere.GetPrim(),slick,.0001)
    cyl(A,p+"/Arm",(.029,0,0),.0014,.058,m["steel"],slick,axis="X")
    cyl(A,p+"/Collar",(.015,0,0),.0040,.004,m["brass"],slick,axis="X")
    cyl(A,p+"/Wire",((.058+REAR+.010)/2,0,0),.00105,REAR+.010-.058,m["steel"],slick,axis="X")
    j=joint(A,"BallPivot",UsdPhysics.RevoluteJoint,slider,p,(0,0,0),(-.23,.23),"Y")
    drive(j,"angular",6.,.2,.021)
    carriage=J+"/ThreadRunner"
    body(A,carriage,socket,.045)
    lead=joint(A,"ThreadLead",UsdPhysics.PrismaticJoint,None,carriage,socket,(-.0020,0.),"X")
    drive(lead,"linear",45000.,65.,65.)
    # The translating nut bears on the two halves of a split retaining lip.
    # When open there is clearance all around the passing ball. At working preload
    # the spherical back of the ball bears against the two solid lands.
    for side,key in [(-1,"Near"),(1,"Far")]:
        path=J+"/"+key+"Land"
        offset=np.array([.0057,side*.0078,0.])
        body(A,path,socket+offset,.012)
        box(A,path+"/Bearing",(0,0,0),(.0015,.002,.009),m["brass"],slick)
        lip=joint(A,key+"Cam",UsdPhysics.PrismaticJoint,carriage,path,offset,
                  (-.0027,0.) if side==1 else (0.,.0027),"Y")
        drive(lip,"linear",48000.,48.,48.)
    n=PARTS["nut"]
    body(A,n,(socket[0],y,PORT),.075)
    annulus(A,n+"/Band",(0,0,0),"X",.008,.0155,.006,m["brass"],A.pmat("knurl",.85,.72),n=24)
    for k in range(16):
        a=2*math.pi*k/16
        cyl(A,n+"/Knurl"+str(k),(0,.0153*math.cos(a),.0153*math.sin(a)),.001,.007,
            m["red"] if k==8 else m["brass"],None,axis="X",n=6)
    j=joint(A,"Thread",UsdPhysics.RevoluteJoint,carriage,n,(0,0,0),(0,THREAD_END),"X")
    drive(j,"angular",0.,.02,.006)


def add_linkage(A,sp,m,slick):
    x,y=sp["xy"]
    rx=x+BALL+REAR
    # At level the selected hole corresponds to the cap's eye height. The upper
    # handle stop takes up the eye clearance and seats the gasket.
    zlow=handle_bottom(sp)
    hp=PARTS["handle"]
    body(A,hp,(rx,y,zlow),.11)
    top=SEAT+.064-zlow
    cyl(A,hp+"/LiftStem",(0,0,(top+.020)/2),.0027,top-.020,m["steel"],slick)
    cyl(A,hp+"/Knob",(0,0,top),.009,.004,m["brass"],A.pmat("knob",.7,.55))
    j=joint(A,"HandleStops",UsdPhysics.PrismaticJoint,None,hp,(rx,y,zlow),(0,HANDLE_TRAVEL),"Z")
    drive(j,"linear",0.,1500.,2.4)
    # Countertop at the handle needs a separate guide with a clear through bore.
    strap=PARTS["strap"]
    rack=rx+.046
    body(A,strap,(rack,y,zlow),.07)
    j=joint(A,"StrapSideplay",UsdPhysics.PrismaticJoint,hp,strap,(0,0,0),(0,.046),"X")
    drive(j,"linear",0.,300.,.60)
    box(A,strap+"/Hanger",(-.023,0,.027),(.050,.006,.004),m["brass"],slick)
    box(A,strap+"/Neck",(0,0,(.025+.010)/2),(.0017,.007,.025-.010),m["steel"],slick)
    # Thin rectangular perforated strip, drilled on a four millimetre pitch.
    for k in range(-2,3):
        annulus(A,strap+"/Hole"+str(k+2),(0,0,.004*k),"X",.00160,.002,.0017,m["steel"],slick,n=12,outer_square=True)
    for s in (-1,1):
        box(A,strap+"/Edge"+str(s+1),(0,s*.003,0.),(.0017,.002,.020),m["steel"],slick)
    clip=PARTS["clip"]
    body(A,clip,(rack,y,zlow),.025)
    j=joint(A,"ClipGuide",UsdPhysics.Joint,strap,clip,(0,0,0),(),None)
    for axis in ("transX","transY","rotX","rotZ","transZ","rotY"):
        low,high={"transZ":(-.008,.008),"rotY":(-17.,17.)}.get(axis,(1.,-1.))
        limit=UsdPhysics.LimitAPI.Apply(j.GetPrim(),axis)
        limit.CreateLowAttr(low)
        limit.CreateHighAttr(high)
    drive(j,"transZ",0.,1250.,1.1)
    drive(j,"rotY",.035,.008,.005)
    # The folded back of this U-clip faces the cabinet opening. The two
    # working lands flank that fold, leaving a channel for the rear wire.
    box(A,clip+"/Bridge",(0,-.0075,.0020),(.017,.0017,.0037),m["bronze"],slick)
    for nm,side in [("inleaf",-1),("outleaf",1)]:
        path=PARTS[nm]
        body(A,path,(rack+side*LEAF_ANCHOR[0],y,zlow+side*LEAF_ANCHOR[2]),.018)
        j=joint(A,nm+"Spring",UsdPhysics.PrismaticJoint,clip,path,side*LEAF_ANCHOR,
                (-LEAF_TRAVEL,0) if side>0 else (0,LEAF_TRAVEL),"X")
        tilt=-math.radians(sp["leaf_guide_deg"])/2
        for attr in (j.GetLocalRot0Attr(),j.GetLocalRot1Attr()):
            attr.Set(Gf.Quatf(math.cos(tilt),0,math.sin(tilt),0))
        drive(j,"linear",1250.,5.,7.,side*.0003)
        # Opposite bearing lands on the wire; pressing both leaves straight
        # removes the spring bite. The canted-hole grip is declared below.
        annulus(A,path+"/Lip",(0,0,0),"X",.00165,.0028,.00045,m["bronze"],A.pmat("leaf_pad",.8,.65),n=16)
        annulus(A,path+"/Leaf",(0,0,0),"X",.0028,.004,.0015,m["bronze"],A.pmat("leaf_pad",.8,.65),n=16,outer_square=True)
        box(A,path+"/Tab",(0,-.0056,.0010),(.0015,.0040,.006),m["bronze"],A.pmat("leaf_pad",.8,.65))


def build_scene(A,spec,backdrop=True):
    colors={"china":(.84,.91,.90), "mint":(.26,.57,.51), "steel":(.64,.70,.73),
            "brass":(.68,.44,.16),"bronze":(.51,.25,.12),"oak":(.41,.26,.15),
            "rubber":(.055,.061,.066),"pipe":(.25,.28,.31),"red":(.83,.12,.055)}
    m={n:A.mat(n,c,.25 if n in ("china","steel","brass") else .48,
               .75 if n in ("steel","brass","bronze") else .05) for n,c in colors.items()}
    pm=A.pmat("vanity",.40,.33)
    slick=A.pmat("guide",.03,.02,"min")
    A.collider_box(ROOT+"/Ground",(0,0,-.025),(20,20,.05),pm)
    A.box(ROOT+"/Floor",(.3,0,-.005),(5,5,.01),m["oak"])
    if backdrop:
        wall=A.mat("TileGlaze",(.61,.75,.76),.32)
        for i in range(12):
            for k in range(6):
                A.box(ROOT+f"/Tile{i}_{k}",(-1.37,-1.9+i*.34,.16+k*.32),(.025,.338,.318),wall,.001)
        box(A,ROOT+"/BathroomWall",(.35,1.76,1.25),(3.45,.06,2.55),wall)
        box(A,ROOT+"/Skirting",(.35,1.723,.065),(3.45,.024,.13),m["mint"])
        box(A,ROOT+"/Mirror",(-1.35,.07,1.51),(.025,1.05,.57),m["steel"])
    add_vanity(A,spec,m,pm)
    add_stopper(A,spec,m,slick)
    add_pivot(A,spec,m,slick)
    add_linkage(A,spec,m,slick)
    info={"station": S.add_station(A,spec)}
    saved=S.ROOT
    try:
        S.ROOT=ROOT+"/Left"
        info["station_left"]=S.add_station(A,{"station":spec["station_left"]})
    finally:
        S.ROOT=saved
    return info


def post_build(H,spec):
    from robodiy_sim import bimanual
    return bimanual.add_second_arm(H,spec,None)


def add_lights(A,spec):
    return S.add_rect_lights(A,[("Ceiling",(.5,-.3,2.8),(1.4,.9),1050.,5100.),
                                ("Door",(.85,-.80,1.05),(.60,.45),520.,4800.),
                                ("Mirror",(-.5,.7,1.8),(.9,.35),540.,5800.)],(.44,0,1.00),dome=(S.TEX+"/polyhaven/empty_warehouse_01_2k.hdr",520.,50.))


def name_of(p):
    if p.startswith(J+"/"):
        return "socket"
    if "/Vanity/" in p:
        leaf=p.split("/Vanity/")[1].split("/")[0]
        return "vanity_"+leaf.removesuffix("Col").rstrip("0123456789")
    return None


def CAMERAS(spec):
    return {"overview":MAIN_CAM, "bowl":((.49,-.08,1.50),(.44,.01,1.14),34.),
            "cabinet":((.59,-.36,.99),(.51,.01,.98),28.),
            "linkage":((.59,-.21,1.03),(.55,.01,.98),40.)}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def rot(q):
    from robodiy_sim.env import quat_to_mat
    return quat_to_mat(np.asarray(q,float))


def visible(env):
    sp=env.spec
    x,y=sp["xy"]
    st={k: env.part_state(k) for k in PARTS}
    pos={k: np.asarray(v["pos"]) for k,v in st.items()}
    rod=pos["rod"]
    direction=rot(st["rod"]["quat_wxyz"])[:,0]
    hp=pos["handle"]
    nt=rot(st["nut"]["quat_wxyz"])
    angle=math.degrees(math.atan2(nt[2,1],nt[1,1]))
    holes=[pos["strap"]+np.array([0,0,i*.004]) for i in range(-2,3)]
    return pos,direction,angle,holes


def update_gauge(env, squeeze, at_stop):
    # Sample the same net forces and stop state as the record. The peak pointer
    # stays visible if the force subsides before the next camera request.
    if not hasattr(env, "_gauge_samples"):
        env._gauge_samples = deque(maxlen=3)
        env._gauge_peak = 0.
        env._gauge_damage = False
        env._gauge_t = -1.
        env._gauge_readings = {}
    t = float(env.world.current_time)
    if t == env._gauge_t:
        return
    if t-env._gauge_t > .05:
        env._gauge_samples.clear()
    env._gauge_t = t
    env._gauge_samples.append((squeeze, squeeze if at_stop else 0.))
    if len(env._gauge_samples) < 3:
        return
    force, stop_force = map(median, zip(*env._gauge_samples))
    peak = max(force, env._gauge_peak)
    if env._gauge_peak < 10. <= peak:
        env.event("clip_squeeze_warning", squeeze_N=force, at_stop=at_stop)
    if stop_force > 18.1 and not env._gauge_damage:
        env.event("clip_stop_overload", squeeze_N=stop_force)
        env._gauge_damage = True
    env._gauge_peak = peak
    x,y = env.spec["xy"]
    for name,load,height in [("Now",force,-.003),("Peak",peak,.004)]:
        reading = min(20., round(load,1))
        if env._gauge_readings.get(name) != reading:
            pointer = env.stage.GetPrimAtPath(GAUGE+"/"+name).GetAttribute("xformOp:translate")
            pointer.Set(Gf.Vec3d(x+.123+.002*reading,y+.036,PORT+.025+height))
            env._gauge_readings[name] = reading


def update_damage(env, crush, face_loads, reverse_mm=0.):
    # Each leaf gets its own contact-pair window. A hit on each of two
    # different leaves cannot combine into a sustained load on either one.
    t = float(env.world.current_time)
    previous = getattr(env,"_damage_t",-1.)
    if t == previous:
        return
    if t-previous > .05:
        env._damage_samples = deque(maxlen=3)
    env._damage_t = t
    env._damage_samples.append((crush,*face_loads,reverse_mm))
    if len(env._damage_samples)<3:
        return
    turn, inner, outer, reverse = map(median,zip(*env._damage_samples))
    if turn > PACKING_LIMIT+.1 and not getattr(env,"_washer_cracked",False):
        env._washer_cracked = True
        env.event("packing_washer_cracked",compression_deg=round(turn,3))
    if reverse > FOLD_LIMIT_MM+.02 and not getattr(env,"_fold_set",False):
        env._fold_set = True
        env.event("clip_fold_reversed",reverse_mm=round(reverse,3))
    feed = max(inner,outer)
    if feed > FACE_LIMIT+.1 and not getattr(env,"_leaf_dished",False):
        env._leaf_dished = True
        env.event("punched_leaf_dished",face_N=round(feed,3),leaf="inleaf" if inner>=outer else "outleaf")


def extra_state(env):
    sp=env.spec
    x,y=sp["xy"]
    p,axis,angle,holes=visible(env)
    rod=p["rod"]
    withdrawal=rod[0]-x-BALL
    ball=withdrawal<=.00075
    compression = max(0., angle-sp["packing_touch_deg"])
    intact = not getattr(env,"_washer_cracked",False)
    engaged = compression >= .9 and intact
    closed = engaged and compression <= 5.1
    # The packing stack takes up the clearance behind the split lip.
    cam = min(1.,max(0.,angle/(sp["packing_touch_deg"]+1.)))
    if not intact:
        cam = 0.
    axial = -.00004*max(0.,angle)
    targets = (round(axial,6), round(.0027*cam,6))
    if targets != getattr(env,"_runner_targets",None):
        for name,target in [("ThreadLead",targets[0]),("NearCam",targets[1]),("FarCam",-targets[1])]:
            UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(J+"/"+name),"linear").GetTargetPositionAttr().Set(target)
        env._runner_targets = targets
    bearing = compression > 0. and intact
    if bearing != getattr(env,"_packing_loaded",None):
        drive_api = UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(J+"/Thread"),"angular")
        drive_api.GetMaxForceAttr().Set(.017 if bearing else .006)
        env._packing_loaded = bearing
    reading = min(10., round(compression,1))
    if getattr(env,"_packing_reading",None) != reading:
        pointer = env.stage.GetPrimAtPath(PACKING_SCALE+"/Follower").GetAttribute("xformOp:translate")
        pointer.Set(Gf.Vec3d(x+BALL+.002*reading,y+.020,PORT+.026))
        env._packing_reading = reading
    # The nut is a short interrupted thread. Its leading lip cannot cross a
    # protruding ball; once the washer bears it prevents axial withdrawal.
    joint_state=(ball or engaged,engaged)
    if getattr(env,"_lip_state",None)!=joint_state:
        env.stage.GetPrimAtPath(J+"/Thread").GetAttribute("physics:upperLimit").Set(THREAD_END if joint_state[0] else 1.)
        env.stage.GetPrimAtPath(J+"/Insertion").GetAttribute("physics:upperLimit").Set(.00045 if engaged else WITHDRAW)
        # The service flats in the guide keep the unseated ball level. The
        # ball rocks freely in the spherical socket after the retaining turn.
        pivot=env.stage.GetPrimAtPath(J+"/BallPivot")
        pivot.GetAttribute("physics:lowerLimit").Set(-16. if engaged else -.23)
        pivot.GetAttribute("physics:upperLimit").Set(16. if engaged else .23)
        env._lip_state=joint_state
    cap=p["stopper"]
    q=rot(env.part_state("stopper")["quat_wxyz"])
    a=math.radians(sp["clock"])
    eye=cap+q@np.array([EYE*math.cos(a),EYE*math.sin(a),PORT-SEAT-sp["eye_lift"]])
    along=float((eye-rod)@axis)
    cross=float(np.linalg.norm(eye-(rod+axis*along)))
    # The line runs through the near tab, with the nose past its far face.
    # Include contact offsets and the elastic penetration in the solver.
    threaded=TIP-BALL+.0011<along<0 and cross<.0008
    caught=ball and threaded
    # Determine passage from the actual wire axis at the three moving planes.
    def at_wire(v, radius):
        t=(v[0]-rod[0])/axis[0]
        return .055<t<REAR+.010 and np.linalg.norm(v[1:]-(rod+t*axis)[1:])<radius
    hole=next((i for i,h in enumerate(holes) if at_wire(h,.0011)),None)
    leaves=all(at_wire(p[n],.00135) for n in ("inleaf","outleaf"))
    clip_frame=rot(env.part_state("clip")["quat_wxyz"])
    clip_axis=clip_frame[:,0]
    separation=float((p["outleaf"]-p["inleaf"])@clip_axis)
    # Signed crossing of the two hole centres in the plane of the fold.
    # The open clip reads negative. Positive travel bends it past flat.
    offset_mm=float((p["inleaf"]-p["outleaf"])@clip_frame[:,2])*1000.
    dial=round(float(np.clip(offset_mm,-2.,1.)),2)
    if dial != getattr(env,"_fold_dial",None):
        pointer=env.stage.GetPrimAtPath(FOLD_SCALE+"/Pointer").GetAttribute("xformOp:translate")
        pointer.Set(Gf.Vec3d(x+.143+.012*dial,y+.036,PORT+.041))
        env._fold_dial=dial
    aligned=abs(offset_mm)<=.32
    if not hasattr(env,"_clip_bite"):
        env._clip_bite=None
        env._clip_ready=False
    if aligned:
        env._clip_bite=None
        env._clip_ready=leaves and hole is not None
    elif env._clip_ready and leaves and hole is not None and offset_mm<=-.48:
        env._clip_bite=hole
    elif not leaves or hole is None:
        env._clip_bite=None
        env._clip_ready=False
    if getattr(env,"_leaf_dished",False) or getattr(env,"_fold_set",False):
        env._clip_bite=None
    bite=env._clip_bite
    if getattr(env,"_last_bite",None)!=bite:
        # The opposing canted lands bite the wire axially when released.
        shift=p["strap"][0]-p["handle"][0]
        index=p["clip"][2]-p["strap"][2]
        for n,v,lo,hi in [("StrapSideplay",shift,0,.046),("ClipGuide",index,-.008,.008)]:
            j=env.stage.GetPrimAtPath(J+"/"+n)
            if n=="ClipGuide":
                limit=UsdPhysics.LimitAPI.Get(j,"transZ")
                lower,upper=limit.GetLowAttr(),limit.GetHighAttr()
            else:
                lower,upper=j.GetAttribute("physics:lowerLimit"),j.GetAttribute("physics:upperLimit")
            lower.Set(float(v-.0001 if bite is not None else lo))
            upper.Set(float(v+.0001 if bite is not None else hi))
        env._last_bite=bite
    def load(part, other, direction):
        net=0.
        for key,v in env.contact_tick.items():
            n=key.split("|")
            if part in n and any(a.startswith(other) for a in n):
                net+=np.dot(v["net"],direction)/8*(1 if n[0]==part else -1)
        return net
    eye_force=load("stopper","rod",(1,0,0))
    pull=load("stopper",("tool:","robot:"),(0,0,1))
    squeeze=round(float(max(0.,-load("outleaf",("tool:","robot:"),clip_axis))+
                        max(0.,load("inleaf",("tool:","robot:"),clip_axis))),3)
    # Measure each spring joint along its canted slide relative to its moving
    # parent. A tilted clip or a single bottomed leaf is not a closed clip.
    local_slide=leaf_slide(sp)
    slide=clip_frame@local_slide
    travels=[float((LEAF_ANCHOR@local_slide)-side*((p[n]-p["clip"])@slide))
             for n,side in [("inleaf",-1),("outleaf",1)]]
    clip_stop=min(travels)>=LEAF_TRAVEL-.00001
    update_gauge(env,squeeze,clip_stop)
    # An axial reaction on a leaf at the free wire end loads its punched
    # land in bending. Shaft bearing after the tip passes is a different load.
    tip = rod + (REAR+.010)*axis
    face_loads = []
    for name in ("inleaf","outleaf"):
        offset = tip-p[name]
        depth = offset@clip_axis
        # The end disk must overlap the thin lip, not the remote handling tab.
        overlapping = np.linalg.norm(offset-depth*clip_axis) <= .0028+.00105
        pressure = max(0.,load(name,"rod",axis)) if abs(depth)<=.0014 and overlapping else 0.
        face_loads.append(round(pressure,4))
    nut_touch = any("nut" in pair.split("|") and ("tool:" in pair or "robot:" in pair)
                    and np.linalg.norm(value["net"])/8 > .005 for pair,value in env.contact_tick.items())
    crush = round(compression,4) if nut_touch else 0.
    reverse = round(max(0.,offset_mm),4) if squeeze>0. else 0.
    was_set = getattr(env,"_fold_set",False)
    update_damage(env, crush, face_loads, reverse)
    if not was_set and getattr(env,"_fold_set",False):
        # The yielded roots retain their bent shape when the hand opens.
        for name,side,travel in zip(("inleaf","outleaf"),(-1,1),travels):
            spring=UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(J+"/"+name+"Spring"),"linear")
            spring.GetTargetPositionAttr().Set(float(-side*np.clip(travel,0.,LEAF_TRAVEL)))
    if getattr(env,"_washer_cracked",False):
        closed = False
    if getattr(env,"_leaf_dished",False) or getattr(env,"_fold_set",False):
        env._clip_bite = bite = None
    low=handle_bottom(sp)
    h=p["handle"][2]-low
    detent= h > HANDLE_TRAVEL-.00055
    if getattr(env,"_detent",None)!=detent:
        d=UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(J+"/HandleStops"),"linear")
        d.GetStiffnessAttr().Set(18000. if detent else 0.)
        d.GetTargetPositionAttr().Set(HANDLE_TRAVEL if detent else 0.)
        d.GetMaxForceAttr().Set(4.5 if detent else 2.4)
        env._detent=detent
    return {"gap_mm":round(float((cap[2]-SEAT)*1000),4),"withdrawal_mm":round(float(withdrawal*1000),3),
            "nut_deg":round(angle,3),"packing_deg":round(compression,4),"loaded_packing_deg":round(crush,4),
            "wire_face_N":max(face_loads),"wire_end_leaf_N":face_loads,"ball_seated":bool(ball),"nut_closed":bool(closed),"caught":bool(caught),"threaded":bool(threaded),
            "level_mm":round(float(axis[2]*REAR*1000),3),"handle_mm":round(float((p["handle"][2]-low)*1000),3),
            "clip_hole":bite,"clip_span_mm":round(float(separation*1000),3),"both_leaves":bool(leaves),
            "web_N":round(max(0.,-eye_force),3),"pull_N":round(max(0.,pull),3),
            "leaf_travel_mm":[round(v*1000,4) for v in travels],"clip_at_stop":bool(clip_stop),"keeper_room_mm":round(float((SEAT+KEEP-cap[2])*1000),3),
            "fold_offset_mm":round(offset_mm,4),"loaded_reverse_mm":reverse,"clip_N":round(squeeze,3)}


def privileged_observation(env):
    sp=env.spec
    p,axis,angle,holes=visible(env)
    x,y=sp["xy"]
    low=handle_bottom(sp)
    # Only exposed surfaces. The cap is round and unmarked; omit its orientation.
    force,moment=env.wrist_wrench()
    return {"wrist_wrench":{"force_N":force.round(3).tolist(),"torque_Nm":moment.round(3).tolist()},"objects":{"stopper":{"rim_center":(p["stopper"]+[0,0,.005]).round(6).tolist(),"rim_radius":.0215},
            "rod":{"collar":(p["rod"]+.015*axis).round(6).tolist(),
                   "tail_end":(p["rod"]+(REAR+.010)*axis).round(6).tolist()},
            "nut":{"pos":p["nut"].round(6).tolist(),"deg":round(angle,3),"packing_scale_ticks":getattr(env,"_packing_reading",0.),"radius":.0155},
            "strap":{"holes":[h.round(6).tolist() for h in holes]},
            "clip":{"fold_dial_mm":getattr(env,"_fold_dial",-1.7),"leaves":[p[n].round(6).tolist() for n in ("inleaf","outleaf")]},
            "handle":{"knob":(p["handle"]+[0,0,SEAT+.064-low]).round(6).tolist()}},
            "fixtures":{"seat":[x,y,SEAT],"keeper_z":SEAT+KEEP,"socket":[x+BALL,y,PORT],
            "level_z":PORT,"handle_stops_z":[SEAT+.064,SEAT+.064+HANDLE_TRAVEL],
            "service_stroke":WITHDRAW,"worktop_z":BT}}


def public_inventory(open_set=True):
    return [{"id":"T00","form":"Franka stock fingers on both arms","stroke_mm":[0,80],"grip_force_limit_N":70},
            {"id":"printer","form":"3D printer at each arm's tool station; three prints shared between arms"}]

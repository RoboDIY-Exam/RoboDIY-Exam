"""A countertop dishwasher with a pull-out stemware cassette.
All lengths in the fixture drawings are mm. World coordinates are metres.
A reduced-coordinate slide carries two sprung, pawl-indexed pivots.
The glassware is free and the pawls, ramp and bar work by contact.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema, PhysicsSchemaTools

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)


TASK_ID = "load-the-stemware-rack"
TITLE = "Load a stemware rack"
GOAL = "Load the wine glass and flute upside down, roll the rack home and prove the spray bar clears both."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
M = ROOT + "/Mech"
ART = M + "/Rail"
DECLARED_JOINTS = [M + "/"]
SIDES = ("wine", "flute")
PARTS = {g: ROOT + "/" + g for g in SIDES}
PARTS.update({"slide": ART + "/slide", "rack": ART + "/rack", "bar": M + "/Rotor/bar"})
PARTS["click"] = M + "/Click/click"
for g in SIDES:
    PARTS.update({g+k: ART + "/" + g+k for k in ("Lift","Comb","Tab")})
SEALABLE = dict.fromkeys(PARTS, False)  # moulded, ribbed feet
IK_SMOOTH = FAST_CONTACTS = True
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
BT = 0.80
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((.89, -.93, 1.63), (.399, .012, .92), 31.)
PIP_OFF = (.105, -.215, .105)
PIP_FOCAL = 42.
FOOTER = "Contact pawls, sprung saddles and rail slide · printer service charges 60 s"
INTRO_LINE = "Two prints · sprung carriers and travel-limited pawls"
COUNTER_X0, COUNTER_X1 = -.34, 1.08
COUNTER_Y0, COUNTER_Y1 = -.45, .78
TRAVEL = 203.
PIVOT = 68.
RAD = {"wine":23.5, "flute":19.}
MASS = .100
EYE = 82.
K = 64.


def make_spec(seed, variant=None):
    rng = np.random.default_rng(181000 + int(seed))
    j = lambda a: round(float(rng.uniform(-a,a)), 5)
    swap = rng.random() > .5
    x,y = .402+j(.014), -.009+j(.014)
    half = .0875+j(.0005)
    dx,dy = .391+j(.026), -.228+j(.023)
    drops = [.0015+j(.00048), .0145+j(.00048)]
    strokes = rng.choice((5.5, 8.5, 11.5), size=2, replace=False)
    # An adjustable snap-in rail end and two independently finished foot blanks.
    home = round(float(rng.uniform(183., 214.)), 3)
    small = round(float(rng.uniform(20., 21.4)), 3)
    large = round(float(rng.uniform(24.7, 25.5)), 3)
    feet = (large, small) if rng.random() < .5 else (small, large)
    # The closer pair of sockets uses a carrier with less spring preload.
    # Full inward tilt on that carrier would drive the feet together.
    valleys = [10,21,32]
    if rng.random() < .5:
        half -= .0055 + j(.0005)
        valleys = [13,24,35]
        a = math.radians(valleys[0])
        radius = feet[int(swap)]
        drops[0] = (165*math.cos(a)+radius*math.sin(a)-158.-.45+j(.10))/1000
    if swap:
        drops.reverse()
    # Two opposite full-thickness arcs survive the wheel finishing of each blank.
    bands = {g:int(rng.integers(16)) for g in SIDES}
    # Annealing and grinding vary between blanks. The snap clip is a separate moulding.
    bead_scale = {g:float(rng.uniform(.70,1.30)) for g in SIDES}
    limits = {g:{kind:round(nominal*scale,3) for kind,nominal in (("edge",8.5),("thin",3.8))}
              for g,scale in bead_scale.items()}
    clip_limit = round(float(rng.uniform(7.,13.)),3)
    hand = int(rng.choice((1,-1)))
    backlash = round(float(rng.uniform(4.5,8.)),3)
    return {"seed":int(seed), "task":TASK_ID, "units":"m", "worktop_z":BT,
            "robot_base":[0.,0.,BT+.012], "clear_top_z":BT+.30,
            "origin":[x,y,BT+PIVOT/1000], "half":half, "drainer":[dx,dy,BT+.009],
            "hub":[x,y+TRAVEL/1000,BT+(PIVOT+3+158)/1000],
            "preload":{g:round(MASS*9.81 - K*d,6) for g,d in zip(SIDES,drops)},
            "station":{"center_xy":[-.02,-.60],"top_z":BT+.32,"opening":[.25,.15],"depth":.27},
            "home_mm":home, "valleys_deg":valleys, "foot_radii_mm":dict(zip(SIDES, feet)),
            "stroke_mm": dict(zip(SIDES, map(float, strokes))), "band_facet":bands,
            "bead_limits_N":limits, "clip_limit_N":clip_limit,
            "ratchet_hand":hand, "ratchet_phase_deg":backlash,
            "hidden":["bead_limits_N and clip_limit_N (amber witness lights under load)",
                      "ratchet_hand and ratchet_phase_deg (direction and play felt at the sprung click)",
                      "home_mm (rail clip recessed under the slide)",
                      "band_facet (read the white arcs on each foot in its current pose)",
                      "foot_radii_mm (read each foot outline or jaw opening at contact)",
                      "preload (spring preloads and which carrier settles farther)",
                      "stroke_mm (matched pawl stop and tooth height inside each quadrant)"]}


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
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
    A.prism(P + "/Kettle", (0.82, 0.62, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    dark = A.mat("KettleBakelite",(.052,.042,.035),.28)
    A.prism(P+"/Lid",(.82,.62,BT+.204),.075,.01,dark,32,r_top=.054)
    A.prism(P+"/Button",(.82,.62,BT+.216),.016,.016,dark,20)
    for i in range(9):
        a = i*math.pi/8
        A.prism(P+f"/Handle{i}",(.82+.071+.046*math.sin(a),.62,BT+.107+.067*math.cos(a)),.011,.036,dark,12)
    A.prism(P + "/FruitBowl", (0.20, 0.60, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.60 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def mm(v):
    return tuple(float(x)*.001 for x in v)


def point(origin, offset):
    return tuple(float(x+y) for x,y in zip(origin,mm(offset)))


def rotate(a,p):
    s,c = math.sin(math.radians(a)),math.cos(math.radians(a))
    x,y,z = p
    return (c*x+s*z,y,c*z-s*x)


def pitch(a):
    return Gf.Quatf(math.cos(math.radians(a/2)),0.,math.sin(math.radians(a/2)),0.)


def block(A,p,c,d,look,pm=None):
    A.box(p,mm(c),mm(d),look,min(.0008,min(d)*.0002))
    if pm:
        A.collider_box(p+"Col",mm(c),mm(d),pm,.00025)


def solid(A,p,points,look,pm):
    pts = [mm(u) for u in points]
    _hull(A,p,pts,look)
    _hull(A,p+"Col",pts,pm=pm,offset=.00022)


def body(A,path,pos,mass,I,com=(0,0,0),angle=0):
    prim = S.rigid(A,path,pos,0.,mass)
    m = UsdPhysics.MassAPI(prim)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*I))
    m.CreateCenterOfMassAttr(Gf.Vec3f(*mm(com)))
    if angle:
        UsdGeom.XformCommonAPI(prim).SetRotate(Gf.Vec3f(0.,float(angle),0.))
    return prim


def root(A,path,pos,contact=False):
    art = UsdGeom.Xform.Define(A.stage,path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art)
    pa.CreateEnabledSelfCollisionsAttr(contact)
    pa.CreateSolverPositionIterationCountAttr(48)
    pa.CreateSolverVelocityIterationCountAttr(8)
    name = path+"/Base"
    body(A,name,pos,.5,(.001,)*3)
    j = UsdPhysics.FixedJoint.Define(A.stage,path+"/FixToWorld")
    j.CreateBody1Rel().SetTargets([name])
    j.CreateLocalPos0Attr(Gf.Vec3f(*pos))
    return name


def joint(A,parent,child,axis,limits,off=(0,0,0),angle=0,k=0,d=0,target=0,cap=None):
    """The drawer slide and the spring lever use the same parent/child frames."""
    angular = axis.islower()
    cls = UsdPhysics.RevoluteJoint if angular else UsdPhysics.PrismaticJoint
    j = cls.Define(A.stage,child+"Joint")
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateAxisAttr(axis.upper())
    j.CreateLocalPos0Attr(Gf.Vec3f(*mm(off)))
    j.CreateLocalRot0Attr(pitch(angle))
    j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    j.CreateLocalRot1Attr(pitch(0))
    j.CreateCollisionEnabledAttr(False)
    j.CreateLowerLimitAttr(limits[0])
    j.CreateUpperLimitAttr(limits[1])
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular" if angular else "linear")
    drv.CreateTypeAttr("force")
    drv.CreateStiffnessAttr(float(k))
    drv.CreateDampingAttr(float(d))
    drv.CreateTargetPositionAttr(float(target))
    drv.CreateTargetVelocityAttr(0.)
    if cap:
        drv.CreateMaxForceAttr(float(cap))
    return PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())


def drainer(A,sp,C):
    p = ROOT+"/Drainer"
    A.xform(p,sp["drainer"])
    block(A,p+"/Tray",(0,0,-4.5),(137,100,9),C["navy"],C["rubber"])
    for i in range(13):
        block(A,p+f"/Rib{i}",((i-6)*10,0,-.1),(3,91,.2),C["steel"])
    for t in [-1,1]:
        for x in [-60,0,60]:
            block(A,p+f"/Post{x+60}_{t+1}",(x,t*35,80),(5,5,162),C["steel"],C["hard"])
        # The two side stays have slots above the draining mat, open toward the aisle.
        for i,(lo,hi) in enumerate([(-64,-35),(-20,20),(35,64)]):
            block(A,p+f"/Stay{i}_{t+1}",((lo+hi)/2,t*30,156),(hi-lo,10,34),C["teal"],C["hard"])
        block(A,p+f"/End{t+1}",(t*56,0,156),(6,55,34),C["teal"],C["hard"])
    block(A,p+"/Divider",(0,0,156),(3,50,34),C["teal"],C["hard"])


def stemware(A,sp,C,g,side):
    p = PARTS[g]
    pos = point(sp["drainer"],(side*27.5,0,.2))
    prim = body(A,p,pos,MASS,(.00032,.00032,.000045),(0,0,66))
    rb = PhysxSchema.PhysxRigidBodyAPI(prim)
    rb.CreateAngularDampingAttr(1.5)
    rb.CreateLinearDampingAttr(.3)
    r = RAD[g]
    look = C[g]
    pm = A.pmat("glass",.55,.45)
    # Two banks of hollow sectors, with a coloured rolled drinking edge.
    prof = [(r-2.2,r,0),(r-.8,r+1.,35),(4,6.2,68)]
    for mat,l in [(pm,None),(None,look)]:
        _shell(A,p+("/BowlCol" if mat else "/Bowl"),
               [mm(v) for v in prof],16 if mat else 32,pm=mat,look=l,offset=.0002)
    _shell(A,p+"/Rim",[mm((r-2.3,r+.15,z)) for z in (0,2.6)],32,look=C["rim"])
    for name,rad,lo,hi in [("Knop",6.3,65,70),("Stem",3.5,69,161)]:
        _hull(A,p+"/"+name+"Col",_prism(_poly(rad*.001,32),lo*.001,hi*.001),pm=pm,offset=.0002)
        A.prism(p+"/"+name,(0,0,(lo+hi)*.0005),rad*.001,(hi-lo)*.001,look,40)
    # The inboard bearing face stays flat. At the outer polygon each vertex
    # has its own edge thickness. A single hull gives a continuous contact face.
    foot_r = sp["foot_radii_mm"][g]
    band = sp["band_facet"][g]
    foot = [pt+[z] for radius,z in ((foot_r-3.5,160.5),(foot_r,165))
            for pt in _poly(radius,32)]
    ring = _poly(foot_r,32)
    # Give the enamel its own top faces. A decal on a continuous glass face
    # can disappear in the glass reflection when viewed from above.
    paint = A.mat("WhiteEnamel",(.98,.98,.98),.8)
    frost = A.mat(g+"SatinFoot",(.12,.49,.62) if g=="wine" else (.72,.38,.11),.72)
    faces = {True:[],False:[]}
    verts = []
    for k,(x,y) in enumerate(ring):
        thick = abs((k-band+8)%16-8) <= 2
        bevel_top = 163.4 if thick else 164.15
        foot.append([x,y,bevel_top])
        for r,z in ((1.-3.5/foot_r,160.5),(1.,bevel_top),
                    (1.,165.),(1.-4.5/foot_r,165.)):
            verts.append(mm((r*x,r*y,z)))
    for k in range(32):
        a,b = 4*k,4*((k+1)%32)
        painted = abs((k+.5-band+8)%16-8)<2
        faces[False].append([a,b,b+1,a+1])
        faces[painted].extend(([a+1,b+1,b+2,a+2],[a+2,b+2,b+3,a+3]))
    faces[False].extend((list(range(124,-1,-4)),list(range(3,128,4))))
    A.mesh(p+"/Foot",verts,faces[False],frost)
    A.mesh(p+"/Enamel",verts,faces[True],paint,double=True)
    _hull(A,p+"/FootCol",[mm(v) for v in foot],pm=pm,offset=.00022)
    for j in range(4):
        q = p+f"/Flute{j}"
        A.xform(q,(0,0,.165),j*45)
        block(A,q+"/Line",(0,0,0),(2*foot_r-6,.7,.3),C["rim"])
    index = p+"/BandIndex"
    A.xform(index,(0,0,.165),band*11.25)
    block(A,index+"/Ink",(0,0,.21),(2*foot_r-2,2.8,.12),C["navy"])


def drawer(A,sp,C):
    o = sp["origin"]
    base = root(A,ART,o,True)
    guide,rack = PARTS["slide"],PARTS["rack"]
    body(A,guide,o,.32,(.002,.004,.006))
    joint(A,base,guide,"Y",(0.,.222),d=36.)
    body(A,rack,o,.52,(.003,.008,.011),(0,0,-30))
    joint(A,guide,rack,"Z",(-.0005,.0045),d=30.)
    p = ROOT+"/Wash"
    A.xform(p,o)
    glide = A.pmat("rollers",.001,.001,"min")
    for side in (-1,1):
        s = str(side+1)
        x = side*145
        # Followers run onto a plateau, over a shallow crest and down into the home notch.
        for i,(ya,yb,z1,z2) in enumerate([(-90,147,0,0),(147,174,0,3.6),(174,179,3.6,3),(179,294,3,3)]):
            pts = [(x+u,y,z) for u in (-7,7) for y,h in [(ya,z1),(yb,z2)] for z in (-68,-50+h)]
            solid(A,p+"/Track"+s+str(i),pts,C["steel"],glide)
        # Faceted nylon roller shoes. Their axles are fixed in the slide.
        wheel = [(x+u,9*math.sin(i*math.pi/12),-41+9*math.cos(i*math.pi/12))
                 for u in (-4,4) for i in range(24)]
        solid(A,rack+"/Wheel"+s,wheel,C["navy"],glide)
        block(A,rack+"/Side"+s,(x,0,-34),(8,153,9),C["teal"],C["hard"])
        block(A,rack+"/End"+s,(0,side*73,-34),(294,6,9),C["teal"],C["hard"])
        block(A,p+"/Curb"+s,(side*159,105,-50),(9,395,36),C["navy"],C["hard"])
        block(A,p+"/Jamb"+s,(side*165,204,53),(10,230,240),C["porcelain"],C["hard"])
        block(A,p+"/Lip"+s,(side*165,88,53),(11,4,240),C["teal"],C["hard"])
    for j in range(15):
        block(A,rack+f"/Rod{j}",((j-7)*19,0,-41),(3,146,3),C["steel"],C["hard"])
    # Flush warning lights on the jamb. Only their appearance changes.
    amber = A.mat("Warning", (1.,.37,.01), emissive=(3.,.68,.01))
    red = A.mat("Fracture",(.95,.015,.015),emissive=(4.,.025,.025))
    for i,kind in enumerate(("Wire","Stem","Foot","Edge","Pawl","Clip","Click")):
        y = 124+27*i
        block(A,p+"/"+kind+"Lens",(165,y,173.1),(9,21,.2),C["navy"])
        lamp = p+"/"+kind+"Light"
        block(A,lamp,(165,y,173.3),(8,19,.2),amber)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(lamp)).MakeInvisible()
        if kind in ("Edge","Pawl","Clip","Click"):
            fault = p+"/"+kind+"Fault"
            block(A,fault,(165,y,173.65),(8,19,.2),red)
            UsdGeom.Imageable(A.stage.GetPrimAtPath(fault)).MakeInvisible()
    block(A,p+"/Sump",(0,110,-65),(310,402,6),C["navy"],C["hard"])
    block(A,p+"/Back",(0,322,53),(340,9,240),C["porcelain"],C["hard"])
    block(A,p+"/Bridge",(0,322,188),(340,10,51),C["steel"],C["hard"])
    block(A,p+"/Feed",(0,262,209),(15,126,10),C["steel"],C["hard"])
    block(A,p+"/Axis",(0,203,201),(11,11,24),C["steel"],C["hard"])
    # Fixed guard over the rear of the pin circle. The front indexing port stays open.
    # A sight window over the click shows its white cap rising on the tooth ramps.
    for name,x,y,w,l in (("Left",-20.75,219,51.5,56),("Right",36.75,219,19.5,56),
                         ("Front",16,199,22,16),("Back",16,236,22,22)):
        block(A,p+"/Hood"+name,(x,y,210),(w,l,6),C["teal"],C["hard"])
    for s in (-1,1):
        block(A,p+f"/Cheek{s+1}",(s*44,203,197),(5,82,22),C["teal"],C["hard"])
    block(A,p+"/Bearing",(0,203,188),(15,15,2),C["steel"])
    # Front bail offset from the parked spray arm. Both sides can be reached from above.
    for i in (-1,1):
        block(A,rack+f"/Bail{i+1}",(-104+i*19,-87,13),(6,33,95),C["navy"],C["hard"])
    block(A,rack+"/Grip",(-104,-94,60),(43,8,14),C["gold"],C["hard"])
    # The leading face of the existing slide keeper meets this clip under the basket.
    # The prismatic joint's backup limit lies beyond every clip position.
    clip_y = sp["home_mm"]-69+2
    clip_material = A.pmat("railClip",.36,.30)
    spring = PhysxSchema.PhysxMaterialAPI.Apply(clip_material.GetPrim())
    spring.CreateCompliantContactStiffnessAttr(3000.)
    spring.CreateCompliantContactDampingAttr(20.)
    block(A,p+"/RailClip",(0,clip_y,-50),(30,4,10),C["coral"],clip_material)
    for side in (-1,1):
        block(A,p+f"/ClipTang{side+1}",(side*8,clip_y,-58.5),(4,2,11),C["coral"])
    # Fixed channel cover hides the adjustment and clears both moving links.
    block(A,p+"/ChannelCover",(0,133,-44),(96,72,.8),C["teal"],C["hard"])
    block(A,guide+"/Keeper",(0,-73,-49),(82,8,5),C["navy"],C["hard"])
    block(A,p+"/Gauge",(148,89,151),(23,4,36),C["porcelain"],C["hard"])
    for i in range(13):
        block(A,p+f"/Scale{i}",(145,86.8,141+2*i),(15 if i%5==0 else 8,.55,.8),
              C["coral" if i==10 else "navy"])


def rotor(A,sp,C):
    o = sp["hub"]
    base = root(A,M+"/Rotor",o)
    p = PARTS["bar"]
    body(A,p,o,.16,(.00058,.00012,.00062),(0,0,9))
    j = joint(A,base,p,"z",(-7200.,7200.),d=.00032,cap=.018)
    j.CreateMaxJointVelocityAttr(360.)
    block(A,p+"/Blade",(0,0,4),(16,211,8),C["navy"],C["hard"])
    for i in range(9):
        block(A,p+f"/Jet{i}",(0,(i-4)*24,8),(7,4,2),C["steel"])
    block(A,p+"/Mark",(0,-99,8.7),(16,12,2),C["gold"],C["hard"])
    for name,r,a,b in [("Socket",16,6,22),("Ring",36,21,26)]:
        A.prism(p+"/"+name,(0,0,(a+b)*.0005),r*.001,(b-a)*.001,C["teal"],48)
        _hull(A,p+"/"+name+"Col",_prism(_poly(.001*r,36),a*.001,b*.001),pm=C["hard"])
    for i in range(8):
        a = (i+.5)*math.pi/4
        x,y = .030*math.sin(a),-.030*math.cos(a)
        A.prism(p+f"/Pin{i}",(x,y,.033),.0035,.014,C["gold" if i==0 else "rim"],16)
        _hull(A,p+f"/PinCol{i}",_prism(_poly(.0035,16),.026,.040,x,y),pm=C["hard"])
    # Face ratchet in the hub. A sprung click rides the ramps in one direction
    # and bears against the upright tooth face in the other.
    ring_mat = A.pmat("polishedAcetal",.06,.04,"min")
    click_mat = A.pmat("springClick",.06,.04,"min")
    spring = PhysxSchema.PhysxMaterialAPI.Apply(click_mat.GetPrim())
    spring.CreateCompliantContactStiffnessAttr(1800.)
    spring.CreateCompliantContactDampingAttr(1.5)
    hand = sp["ratchet_hand"]
    for i in range(8):
        steep = 45 + 45*i + hand*sp["ratchet_phase_deg"]
        pts = [(r*math.cos(math.radians(a)),r*math.sin(math.radians(a)),z)
               for a,top in ((steep,30.5),(steep+hand*37,26.35))
               for r in (18.,26.) for z in (26.,top)]
        solid(A,p+f"/RatchetTooth{i}",pts,C["gold"],ring_mat)
    q = 22/math.sqrt(2)
    seat = point(o,(q,q,26.8))
    support = root(A,M+"/Click",seat)
    click = PARTS["click"]
    body(A,click,seat,.006,(1.e-6,)*3)
    joint(A,support,click,"Z",(0.,.0055),k=22.,d=.08)
    nose = click+"/Toe"
    A.xform(nose,(0,0,0),45)
    block(A,nose+"/Shoe",(0,0,2),(3.8,1.7,4),C["coral"],click_mat)
    block(A,click+"/Stem",(0,0,10),(2.6,2.6,15),C["steel"])
    block(A,click+"/Flag",(0,0,18),(7,7,2),C["rim"])


def cradle(A,sp,C,g,side):
    """A detent is an actual radial slider running over a row of bevelled teeth."""
    rack = PARTS["rack"]
    lift,comb,tab = [PARTS[g+k] for k in ("Lift","Comb","Tab")]
    x = 1000*sp["half"]*side
    origin = point(sp["origin"],(x,0,0))
    a = -sp["valleys_deg"][0]*side
    m1,m2,m3 = .09,.110,.014
    bearing = A.pmat("bearing",.12,.08,"min")
    block(A,rack+"/"+g+"Guide",(x,48,-13),(23,14,44),C["navy"],C["hard"])
    body(A,lift,origin,m1,(.00033,.00021,.00026),(0,-18,19))
    pre = ((m1+m2+m3)*9.81+sp["preload"][g])/K
    joint(A,rack,lift,"Z",(-.020,0.),(x,0,0),k=K,d=8.8,target=pre)
    block(A,lift+"/Spindle",(0,0,-12),(8,111,7),C["steel"],C["hard"])
    block(A,lift+"/Foot",(0,47,-2),(14,10,25),C["gold"],C["hard"])
    block(A,lift+"/Pillar",(0,-55,21),(9,8,70),C["teal"],C["hard"])
    base = lift+"/Quadrant"
    # Keep the fan on the outside of the basket. Pitch is eleven degrees.
    travel = sp["stroke_mm"][g]
    crown = 64.8 + travel - 2.4  # 2.4 mm between clearing the crown and the captive stop
    teeth = [sp["valleys_deg"][0]-5.5+11*i for i in range(4)]
    # One bearing face spans each valley. A seam at the parked nose can
    # pinch it between a sector end face and the neighbouring tooth.
    rim = [teeth[0]-5.7, *teeth, teeth[-1]+5.7]
    solid(A,base,[rotate(-side*u,(0,y,z)) for u in rim for z in (48,65.28)
                  for y in (-60,-51)],C["teal"],bearing)
    for i,centre in enumerate(teeth):
        aa = -side*centre
        def arc(u,z,y):
            return rotate(aa+u,(0,y,z))
        solid(A,lift+"/Tooth"+str(i),[arc(s*w,z,y) for s in (-1,1)
              for w,z in ((3.6,64.4),(3.6,66.8),(1.55,crown)) for y in (-60,-51)],C["navy"],bearing)
        _hull(A,lift+"/Shield"+str(i),[mm(arc(u,z,y)) for u in (-5.7,5.7)
              for z in (65,76) for y in (-61.2,-60.6)],look=C["teal"])
    for i in range(3):
        mark = lift+f"/Index{i}"
        A.xform(mark)
        UsdGeom.XformCommonAPI(A.stage.GetPrimAtPath(mark)).SetRotate(Gf.Vec3f(0.,float(-side*sp["valleys_deg"][i]),0.))
        block(A,mark+"/Line",(0,-60.3,62),(2,.8,6),C["rim"])
    cp = body(A,comb,origin,m2,(.00032,.00031,.0002),(3,6,32),a)
    # Only the pawl is meant to rub on its sector. The basket clears the rotating frame.
    UsdPhysics.FilteredPairsAPI.Apply(cp).CreateFilteredPairsRel().SetTargets([Sdf.Path(rack)])
    lim = (-22.6,.6) if side==1 else (-.6,22.6)
    joint(A,lift,comb,"y",lim,angle=a,d=.0038)
    r = RAD[g]
    for t in (-1,1):
        b = str(t+1)
        block(A,comb+"/Pad"+b,(t*.64*r,0,-2.5),(8,2*r+12,5),C["coral"],C["rubber"])
        block(A,comb+"/Guard"+b,(t*(r+3.25),0,1),(4,15,6),C["teal"],C["hard"])
        block(A,comb+"/Tie"+b,(t*(r+2)/2,0,-5.5),(r+8,5,5),C["steel"],C["hard"])
        block(A,comb+"/Tine"+b,(t*6.6,1,101),(4,18,6),C["gold"],C["hard"])
        block(A,comb+"/End"+b,(t*6.6,-7,101),(4,4,7),C["coral"],C["hard"])
    block(A,comb+"/Head",(0,11,101),(18,5,6),C["gold"],C["hard"])
    block(A,comb+"/Bow",(0,41,48),(6,6,109),C["teal"],C["hard"])
    block(A,comb+"/Axle",(0,0,-6),(7,95,7),C["steel"],C["hard"])
    block(A,comb+"/Cross",(0,26,101),(6,31,6),C["teal"],C["hard"])
    block(A,comb+"/Stem",(0,-46.5,36),(7,6,84),C["teal"],C["hard"])
    block(A,comb+"/Sleeve",(0,-46,74),(14,8,13),C["navy"],C["hard"])
    off = (0,-56,EYE)
    body(A,tab,point(origin,rotate(a,off)),m3,(1.2e-6,1.2e-6,8e-7),(0,0,-6),a)
    joint(A,comb,tab,"Z",(-.0004,travel/1000),off,k=115.,d=1.,target=-.0035)
    block(A,tab+"/Pawl",(0,0,-12),(3.94,8,10.4),C["steel"],bearing)
    for i in (-1,1):
        block(A,tab+f"/Cheek{i+1}",(i*4.6,0,0),(3.2,9,14),C["coral"],C["hard"])
        block(A,tab+f"/Rung{i+1}",(0,0,5.7*i),(7,9,3.4),C["coral"],C["hard"])
    block(A,tab+"/Stripe",(0,-4.7,-14),(2.5,.7,6),C["rim"])


def add_task(A,sp):
    UsdGeom.Scope.Define(A.stage,M)
    C = {k:A.mat(k,rgb,.28,.65 if k=="steel" else .08)
         for k,rgb in dict(navy=(.035,.085,.145),teal=(.035,.39,.42),porcelain=(.83,.89,.90),
                           steel=(.53,.63,.70),gold=(.99,.58,.055),coral=(.95,.20,.085),
                           rim=(.96,.98,.99)).items()}
    C.update(wine=A.mat("SeaGlass",(.23,.72,.86),.18,opacity=.66),
             flute=A.mat("AmberGlass",(.97,.64,.24),.16,opacity=.72),
             hard=A.pmat("polymer",.36,.30),rubber=A.pmat("silicone",1.1,.95))
    drainer(A,sp,C)
    drawer(A,sp,C)
    rotor(A,sp,C)
    for g,s in zip(SIDES,(1,-1)):
        stemware(A,sp,C,g,s)
        cradle(A,sp,C,g,s)
    return PARTS.copy()


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.),
             ("Spot", (0.55, 0.0, 1.50), (0.25, 0.25), 260., 5000.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 2 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def name_of(p):
    if p.endswith("/Wash/RailClipCol"):
        return "rail_clip"
    for name in ("Wash","Bench","Drainer"):
        if "/"+name+"/" in p:
            return name.lower()


def CAMERAS(spec):
    return {"overview":MAIN_CAM,
            "drainer":((.39,-.232,1.28),(.39,-.228,.9),28.),
            "basket":((.40,-.02,1.46),(.40,-.01,.88),23.),
            "rear_tab":((.471,-.153,.963),(.46,-.063,.93),24.),
            "front_tab":((.326,-.153,.963),(.34,-.063,.93),24.),
            "scale":((.425,-.365,1.029),(.425,.112,1.029),27.),
            "wash":((.40,.194,1.49),(.40,.20,.93),23.)}


def privileged_observation(env):
    sp = env.spec
    obj = {k:{u:np.round(v,6).tolist() for u,v in env.part_state(k).items() if u in ("pos","quat_wxyz")} for k in PARTS}
    for g in SIDES:
        obj[g].update(rim_radius_m=RAD[g]/1000,height_m=.165,
                      foot_thickness_m=.0045,stem_radius_m=.0035,mass_kg=MASS,
                      note="Origin at rim centre, local +z to foot")
    return {"objects":obj,"fixtures":{"origin":sp["origin"],"drainer":sp["drainer"],
            "half_pitch_m":sp["half"],"bar_axis":sp["hub"],
            "hub_pin_radius_m":.0035,"pin_circle_radius_m":.030,"hub_pin_top_m":.040,
            "handle_offset_m":[-.104,-.094,.060],"tab_eye_m":[.006,.009,.008],
            "tab_radius_m":.082,"pad_pitch_factor":1.28,"comb_height_m":.101,
            "slot_width_m":.0092,"drainer_slot_m":.015,"drainer_guard_top_m":.173,
            "bail_size_m":[.043,.008,.014],"bar_size_m":[.016,.211,.008],
            "pin_count":8,"first_pin_from_negative_y_deg":22.5,"pad_width_m":.008,
            "tine_tip_local_y_m":-.009,"valleys_deg":sp["valleys_deg"],"sector_radius_m":.065,
            "jaw_clearance_note":"Drainer guards relative to the mat. Pads at local z=0. Slots face -y.",
            "worktop_z":BT,"robot_base_xyz":sp["robot_base"],
            "note":"Rack travels along +y. Comb origins at saddle pivots, tab origins at eye centres."}}


def on_contact_wants(n0,n1):
    def pair(part, other):
        if other.startswith(("tool:", "robot:")):
            return part in SIDES or part.endswith("Tab")
        return part in SIDES and (other.endswith("Comb") or other == "bar")
    return pair(n0,n1) or pair(n1,n0)


def _frame(env,name):
    # One pose per body per physics step, even when several bowl sectors touch.
    if name not in env._frames:
        state = env.part_state(name)
        env._frames[name] = (np.asarray(state["pos"]), _R(state["quat_wxyz"]))
    return env._frames[name]


def _feature(g,c,u,v,foot_radius):
    """Contact in glass and fixture coordinates (mm). Allow for the two contact skins."""
    x,y,z = u
    r = math.hypot(x,y)
    if c=="bar":
        return "foot" if 160 <= z <= 165.5 and r <= foot_radius+.5 else None
    a,b,h = v
    radius = RAD[c[:-4]]
    # Drinking edge on the silicone pad itself, excluding guard, tie and axle.
    if (-.5 <= z <= 3.1 and RAD[g]-3 <= r <= RAD[g]+.6
            and abs(abs(a)-.64*radius) <= 4.5 and abs(b) <= radius+6.5 and -5.5 <= h <= .5):
        return "wire1" if a<0 else "wire2"
    # The thin shaft against a tine, its end cap or the closed end of the slot.
    if 69.5 <= z <= 160.5 and abs(r-3.5) <= .55:
        tine = 4.1 <= abs(a) <= 9.1 and -8.5 <= b <= 10.5 and abs(h-101) <= 3.5
        tip = 4.1 <= abs(a) <= 9.1 and -9.5 <= b <= -4.5 and abs(h-101) <= 4
        head = abs(a) <= 9.5 and 8 <= b <= 14 and abs(h-101) <= 3.5
        if tine or tip or head:
            return "stem"
    return None


def _keeper_impulse(env, glass, tab, origin, radial):
    """Signed normal impulse on the undersides of the two rungs, outward positive."""
    # The contact hook sorts the two body names but the impulse still acts on
    # PhysX collider 0. Read the original order once per loaded tab per step.
    if (tab, "keeper") in env._frames:
        return
    env._frames[tab, "keeper"] = True
    if not hasattr(env, "_rung_faces"):
        env._rung_faces = {
            g: {PhysicsSchemaTools.sdfPathToInt(Sdf.Path(PARTS[g+"Tab"]+f"/Rung{i}Col")): bottom
                for i, bottom in ((0, -7.4), (2, 4.0))}
            for g in SIDES}
    faces = env._rung_faces[glass]
    headers, points = env.sim_if.get_contact_report()
    outward = 0.
    for h in headers:
        if h.collider0 in faces:
            bottom, other, sign = faces[h.collider0], h.collider1, 1.
        elif h.collider1 in faces:
            bottom, other, sign = faces[h.collider1], h.collider0, -1.
        else:
            continue
        if not env.name_of(PhysicsSchemaTools.intToSdfPath(other)).startswith(("robot:", "tool:")):
            continue
        for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
            p = points[i]
            height = (np.asarray(p.position)-origin) @ radial * 1000
            if abs(height-bottom) <= .65:
                outward += sign * (np.asarray(p.impulse) @ radial)
    key = (glass, tab, "stop")
    env._impulses[key] = env._impulses.get(key, 0.) + outward


def on_contact(env,n0,n1,points,friction=()):
    if not points or not on_contact_wants(n0,n1):
        return
    if not hasattr(env,"_impulses"):
        env._impulses = {}
    k = env.world.current_time_step_index
    if k != getattr(env,"_frame_step",None):
        env._frame_step,env._frames = k,{}
    if n0.startswith(("tool:", "robot:")) or n1.startswith(("tool:", "robot:")):
        part, hand = (n1, n0) if n0.startswith(("tool:", "robot:")) else (n0, n1)
        origin, rot = _frame(env, part)
        if part in SIDES:
            # Split the two opposed contacts before summing. The platform names
            # both finger carriages alike. Split along their actual closing axis.
            if "hand_axis" not in env._frames:
                env._frames["hand_axis"] = _R(env.hand_pose()[1])[:,1]
            closing = env._frames["hand_axis"]
            foot_radius = env.spec["foot_radii_mm"][part]
            for pos, impulse in points:
                local = (pos-origin) @ rot * 1000
                if 162.8 <= local[2] <= 165.6 and abs(math.hypot(*local[:2])-foot_radius) <= .6:
                    side = int((pos-origin) @ closing > 0)
                    vec = np.asarray(impulse) @ rot
                    env._impulses.setdefault((part,hand,"edge"+str(side)),np.zeros(2))[:] += vec[:2]
                    azimuth = math.atan2(local[1],local[0]) * 16/math.pi
                    offset = (azimuth-env.spec["band_facet"][part]+8)%16-8
                    if abs(offset)>2.+1e-6:
                        env._impulses.setdefault((part,hand,"thin"+str(side)),np.zeros(2))[:] += vec[:2]
        else:
            g = part[:-3]
            pivot, frame = _frame(env, g+"Comb")
            lift = (origin-pivot) @ frame[:,2]*1000 - EYE
            if lift >= env.spec["stroke_mm"][g]-.25:
                _keeper_impulse(env, g, part, origin, rot[:,2])
            for pos, impulse in points:
                x,y,z = (pos-origin) @ rot * 1000
                if abs(y)>5.1 or abs(x)>6.8 or abs(z)>7.9:
                    continue
                local = np.asarray(impulse) @ rot
                if lift < env.spec["stroke_mm"][g]-2.4:
                    env._impulses[(g,hand,"side")] = env._impulses.get((g,hand,"side"),0.)+local[0]
        return
    g,c = (n0,n1) if n0 in SIDES else (n1,n0)
    pg,Rg = _frame(env,g)
    pc,Rc = _frame(env,c)
    for p,j in points:
        if not any(j):
            continue
        kind = _feature(g,c,1000*((p-pg)@Rg),1000*((p-pc)@Rc), env.spec["foot_radii_mm"][g])
        if kind is None:
            continue
        push = np.asarray(j)
        if kind=="stem":
            axis = Rg[:,2]
            push = push - (push@axis)*axis
        env._impulses.setdefault((g,c,kind),np.zeros(3))[:] += push


def _lights(env,wire,stem,foot,edge_ratio,pawl,clip,click):
    # Show even a brief high reading long enough to inspect after the move.
    now = env.world.current_time
    if not hasattr(env,"_lit_until"):
        env._lit_until = {}
    for kind,value,limit in (("Wire",wire,12),("Stem",stem,9),("Foot",foot,6),("Edge",edge_ratio,1),("Pawl",pawl,1),("Clip",clip,env.spec["clip_limit_N"]),("Click",click,2.4)):
        lit = kind in env._lit_until
        if value >= round(.55*limit, 4):
            env._lit_until[kind] = now+5.
        elif lit and now >= env._lit_until[kind]:
            del env._lit_until[kind]
        if lit != (kind in env._lit_until):
            lens = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Wash/"+kind+"Light"))
            if lit:
                lens.MakeInvisible()
            else:
                lens.MakeVisible()


def _fracture_lights(env, service, clip, click):
    if not hasattr(env,"_load_history"):
        env._load_history = {}
        env._fault_lamps = set()
    def latch(key, lamp, load, limit):
        history = env._load_history.setdefault(key,[False,False])
        high = load > limit + .01
        if lamp not in env._fault_lamps and sum(history)+high >= 2:
            env._fault_lamps.add(lamp)
            UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Wash/"+lamp+"Fault")).MakeVisible()
        history[:] = [history[-1],high]
    for g, loads in service.items():
        for feature, limit in (*env.spec["bead_limits_N"][g].items(),("stop",8.),("side",4.)):
            latch((g,feature), "Edge" if feature in ("edge","thin") else "Pawl", loads[feature], limit)
    latch("rail_clip", "Clip", clip, env.spec["clip_limit_N"])
    latch("hub_click", "Click", click, 2.4)


def extra_state(env):
    """Net normal push per contact region over the same interval as the platform's N."""
    loads = {g:[0.]*3 for g in SIDES}
    feet = dict.fromkeys(SIDES,0.)
    service = {g:dict(edge=0.,thin=0.,stop=0.,side=0.) for g in SIDES}
    for (glass,fixture,kind),impulse in getattr(env,"_impulses",{}).items():
        magnitude = max(0., impulse) if kind == "stop" else np.linalg.norm(impulse)
        force = round(float(magnitude)*30,4)
        if kind.startswith(("edge","thin")):
            service[glass][kind[:-1]] += force
        elif kind in ("stop","side"):
            service[glass][kind] += force
        elif kind=="foot":
            feet[glass] = force
        else:
            name = glass if glass+"Comb"==fixture else glass+"_cross"
            loads.setdefault(name,[0.]*3)[("wire1","wire2","stem").index(kind)] = force
    # Keep a sum of rounded jaw readings at the recorder's precision. An exact
    # limit must not trip from binary roundoff in the sum.
    for readings in service.values():
        for kind, value in readings.items():
            readings[kind] = round(value,4)
    env._impulses = {}
    pair = env.contact_tick.get("rail_clip|slide")
    clip = env._contact_row(pair)["N"] if pair else 0.
    # Net normal load between wheel and click, including its light axial preload.
    click_pair = env.contact_tick.get("bar|click")
    click = env._contact_row(click_pair)["N"] if click_pair else 0.
    bead = max(service[g][k]/v for g in SIDES for k,v in env.spec["bead_limits_N"][g].items())
    _lights(env,max(max(f[:2]) for f in loads.values()),max(f[2] for f in loads.values()),max(feet.values()),
            bead,
            max(max(v["stop"]/8.,v["side"]/4.) for v in service.values()),clip,click)
    _fracture_lights(env,service,clip,click)
    return {"click_N":click, "fracture_lights":sorted(env._fault_lamps),"wire_stem_N":loads,"foot_N":feet,"service_N":service,"warnings":sorted(env._lit_until)}

"""Countertop ice dispenser. All ice motion is due to contact and gravity."""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "clear-the-ice-dispenser"
TITLE = "Clear a jammed ice dispenser"
GOAL = "Free the trapped crescent into the waste dish, then dispense the reserve piece into the cup and reset the bin."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
MECH = ROOT + "/Mech"
ART = MECH + "/Drive"
PAD = MECH + "/Stripper"
BENCH_Z = .86
DECK = .990
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.27, -.61, 1.64), (.36, -.045, 1.00), 31.)
PIP_OFF = (.085, -.080, .19)
PIP_FOCAL = 47.
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = IK_SMOOTH = True
PARTS = {"jam": ROOT + "/Crescent", "reserve": ROOT + "/Reserve",
         "paddle": ART + "/Paddle", "hub": ART + "/Hub",
         "stripper": PAD + "/Link", "slide": MECH + "/Gate"}
SEALABLE = dict.fromkeys(PARTS, False)  # wet, frosted ice and ribbed fittings
DECLARED_JOINTS = [ART + "/", PAD + "/", MECH + "/Slide"]
TRAVEL = .024
CENTRE = .0095


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    u = lambda a,b: float(rng.uniform(a,b))
    side = int(rng.choice([-1,1]))
    preload = u(3.,6.)
    slack = u(5.,12.)
    tail = u(19.7,21.1)
    x,y = u(.424,.456),u(-.012,.012)
    dish = [u(.38,.48),u(-.235,-.19)]
    feed,detent,split = u(-.0068,.0068),u(1.6,2.7),u(.25,.75)
    # A staggered pair. All six ordered combinations have equal probability.
    offsets = (-2.,2.,0.)
    front = offsets[int(u(0,3))]
    rear = float(rng.choice([a for a in offsets if a != front]))
    # The two sides thaw unevenly. The ends keep the original mould centre.
    cheeks = rng.choice([5.5,7.4,9.3], size=2).tolist()
    # Interchangeable chute inserts have different deck cutbacks and matching
    # travel stops. The overrun allowance is measured at the hub, including play.
    edge, stop = ((-7.,219.), (9.,197.), (24.,179.))[int(rng.integers(3))]
    waist_strength = u(.7, 1.3) * .86
    web_strength = u(.7, 1.3) * 4.
    web_x = float(rng.choice([-1, 1])) * u(7., 14.)
    return {"seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BENCH_Z,
            "robot_base": [0.,0.,.872], "clear_top_z": DECK+.080,
            "axis": [x,y], "deck": DECK, "dish": dish,
            "cup": [x-.065,y-.024], "blue_deg": 90., "feed_x": feed,
            "side": side, "preload_N": preload, "tail_mm": tail, "play_deg": slack,
            "detent_N": detent, "split": split,
            "waist_limit_N": waist_strength, "web_limit_N": web_strength, "web_x_mm": web_x,
            "edge_mm": edge, "bumper_deg": stop+54.,
            "cheeks_mm": cheeks, "fork_mm": front, "rear_mm": rear,
            "station": {"center_xy": [.12,-.60], "top_z": 1.16,
                        "opening": [.25,.15], "depth": .27},
            "hidden": ["waist_limit_N","web_limit_N","web_x_mm","edge_mm","bumper_deg","cheeks_mm","side","preload_N","tail_mm","play_deg","split","detent_N","fork_mm","rear_mm"]}


def workspace(spec):
    return {"x": [-.35,.95], "y": [-.80,.85], "z": [.86,1.56]}


def mm(v):
    return tuple(float(x)*.001 for x in v)


def box(A, path, lo, hi, mat, pm=None, bevel=.45):
    """Bounds in mm, in the local frame. Deck coordinates have zero at the spindle."""
    size = mm(np.subtract(hi,lo))
    c = mm(np.add(hi,lo)*.5)
    A.box(path,c,size,mat,min(bevel*.001,min(size)*.22))
    if pm is not None:
        A.collider_box(path+"Col",c,size,pm,.0003)


def hull(A,path,pts,mat,pm):
    A.make_collider(A.hull(path,[mm(v) for v in pts],mat),pm,.0003)


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(48); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def _spring_slider(A, path, base, link, axis_world, travel, preload, k, link_pos):
    """Prismatic joint base->link along axis_world (unit, one of +-x/+-y) with coordinate s = retraction (0 = stop,
    s > 0 pushes the link back by s). Drive: stiffness k, target -preload/k -> force at the stop = preload."""
    st = A.stage
    j = UsdPhysics.PrismaticJoint.Define(st, path)
    j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([link])
    ax = {(1, 0): "X", (-1, 0): "X", (0, 1): "Y", (0, -1): "Y"}[(int(round(axis_world[0])), int(round(axis_world[1])))]
    sign = axis_world[0] + axis_world[1]           # +1: retraction along +axis, -1: along -axis
    j.CreateAxisAttr(ax)
    bp = np.asarray(A.stage.GetPrimAtPath(base).GetAttribute("xformOp:translate").Get(), float)
    lp = np.asarray(link_pos, float)
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, lp - bp))); j.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    lo, hi = (0.0, travel) if sign > 0 else (-travel, 0.0)
    j.CreateLowerLimitAttr(lo); j.CreateUpperLimitAttr(hi)
    j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(k)); d.CreateDampingAttr(60.0)
    d.CreateTargetPositionAttr(float(-sign * preload / k)); d.CreateMaxForceAttr(500.0)
    return path


def add_backdrop(A,spec):
    P = "/World/Kitchen"
    cream = A.mat("Linen",(.79,.76,.68),.7)
    tile = A.mat("SeaGlass",(.25,.45,.43),.25)
    steel = A.mat("Brushed",(.54,.56,.59),.34,.82)
    A.box(P+"/Floor",(0,0,-.01),(6,6,.02),cream)
    A.box(P+"/Wall",(-1.25,0,1.5),(.1,6,3.),cream)
    for i in range(10):
        y = -2.25+.5*i
        A.box(P+f"/Door{i}",(-1.01,y,1.96),(.38,.494,.81),cream,.006)
        A.box(P+f"/Pull{i}",(-.8,y-.16,1.65),(.025,.09,.015),steel)
        for j in range(4):
            A.box(P+f"/Tile{i}_{j}",(-1.195,y+.25*(j%2),.96+.16*j),(.02,.496,.157),tile)
    A.box(P+"/Counter",(-.86,0,.85),(.7,5,.05),steel)
    A.box(P+"/Base",(-.87,0,.42),(.64,5,.84),tile)
    A.box(P+"/Fridge",(-.60,1.04,1.),(.85,.76,2.),steel,.03)
    for i,z in enumerate((.38,1.37)):
        A.box(P+f"/FridgeDoor{i}",(-.14,1.04,z),(.09,.758,(.74,1.21)[i]),steel,.014)
        A.box(P+f"/Bar{i}",(-.062,.775,z),(.033,.025,.34),cream,.008)
    return {"kitchen": P}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.42, .45, .47), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # kitchen island: steel frame, quartz worktop, robot riser
    beech = A.mat("Quartz", (.32, .29, .26), .55)
    frame = A.mat("BenchFrame", (.22, .24, .27), .45, .5)
    x0, x1, y0, y1 = -0.30, 0.90, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), beech, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.05, 0.05, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Shelf", ((x0 + x1) / 2, 0, 0.18), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.02), frame, .002)
    A.box(ROOT + "/Bench/Drawer", (x1 - 0.30, y0 + 0.03, BENCH_Z - 0.10), (0.45, 0.02, 0.12), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.70, .72, .74), stripe=(.10, .35, .80), cabinet=True)
    x,y = spec["axis"]
    A.xform(ROOT+"/Bin",(x,y,DECK))
    mats = {n:A.mat(n,c,.32) for n,c in {
        "navy":(.026,.069,.119),"teal":(.02,.33,.36),"ivory":(.80,.85,.83),
        "gold":(.98,.46,.05),"blue":(.018,.20,.91),"red":(.83,.16,.07),
        "white":(.98,.98,.98),"green":(.26,.69,.27),"yellow":(1.,.82,.018)}.items()}
    mats["glass"] = A.mat("Copolyester",(.52,.75,.81),.16,opacity=.26)
    pm = A.pmat("acetal",.24,.19)
    add_bin(A,spec,mats,pm)
    add_rotor(A,spec,mats,pm)
    add_stripper(A,spec,mats,pm)
    add_feed(A,spec,mats,pm)
    add_ice(A,spec)
    info["dispenser"] = PARTS
    return info


def add_bin(A,sp,m,pm):
    P = ROOT+"/Bin"
    def b(n,lo,hi,c):
        box(A,P+"/"+n,lo,hi,m[c],pm,1.4)
    # One uninterrupted runway through the feed arc, ending at the mouth of the chute.
    b("Deck",(-25,-90,-8),(97,97,0),"teal")
    edge = sp["edge_mm"]
    b("Wing",(-105,edge,-8),(-25,97,-.25),"teal")
    b("Return",(-105,-90,-8),(-25,-61,0),"teal")
    b("Bridge",(-105,-61,-8),(-97,edge,0),"teal")
    b("Pedestal",(-12,-71,-126),(80,73,-8),"ivory")
    b("Foot",(-108,-95,-130),(102,106,-126),"navy")
    b("Apron",(-9,-72,-45),(79,-71,-16),"navy")
    for i in range(6):
        b(f"Vent{i}",(5+i*11,-73,-38),(11+i*11,-72,-23),"teal")
    for i,sy in enumerate((-1,1)):
        b(f"Post{i}",(-103,sy*81-5,-126),(-92,sy*81+5,-8),"ivory")
    # A curved guide keeps the second piece against the vane through the feed arc.
    S.ring_colliders(A,P+"/Guide",(0,0),.059,.062,0.,.020,pm,n=48,
                     skip=lambda a: a<55 or a>199,visual_mat=m["glass"])
    # Flared discharge below a dark outlet surround.
    for i,(a,d) in enumerate(((edge,21),(-61,-70))):
        hull(A,P+f"/Chute{i}",[(x,y+e,z) for x in (-99,-22) for y,z in ((a,-6),(d,-37))
                                  for e in (-1,1)],m["glass"],pm)
    b("ChuteOuter",(-100,-63,-37),(-97,max(22,edge+1),-6),"glass")
    b("ChuteInner",(-25,-63,-37),(-22,max(22,edge+1),-6),"glass")
    for i in range(3):
        b(f"Rail{i}",(-105,-59+17*i,0),(-98,-47+17*i,5),"navy")
    # Wide square cup and contrasting waste dish.
    for name,xy,z,w,h,col in (("Cup",sp["cup"],BENCH_Z+.004,50,73,"blue"),
                              ("Dish",sp["dish"],BENCH_Z,63,32,"red")):
        p = ROOT+"/"+name
        A.xform(p,(*xy,z))
        box(A,p+"/Bottom",(-w-3,-w-3,0),(w+3,w+3,5),m[col],pm,1.5)
        for k,s in enumerate((-1,1)):
            a=s*(w+1.5)
            box(A,p+f"/Side{k}",(a-1.5,-w,5),(a+1.5,w,5+h),m[col],pm,1.)
            box(A,p+f"/End{k}",(-w-3,a-1.5,5),(w+3,a+1.5,5+h),m[col],pm,1.)
        box(A,p+"/Inset",(-w+1,-w+1,5),(w-1,w-1,5.12),m["ivory"])
    # Hood and the two inspection windows flank the only lifting well.
    b("Lip/Cap",(61.9,-45,20),(90,45,29),"ivory")
    for i,s in enumerate((-1,1)):
        y=s*44
        # The overhanging noses hide the projecting tip. Both ends flare into the well.
        hull(A,P+f"/Lip/Nose{i}",[(x,s*v,z) for x,v in ((57.25,15),(57.25,23.2),
             (62,28),(66,28),(66,12),(61.9,12)) for z in (20,29)],m["ivory"],pm)
        b(f"Lip/Cheek{i}",(29,y-2,20),(80,y+2,36),"ivory")
        b(f"Window{i}",(76,y-2,0),(83,y+2,20),"glass")
        b(f"Rim{i}",(29,y-1,36),(80,y+1,37),"navy")
    b("Spine",(82,-45,0),(90,45,22),"ivory")
    b("Inspection",(76,-34,29),(84,34,30),"navy")
    for i in range(-5,6):
        a = math.radians(i*5.)
        if i:
            x,y = 55*math.sin(a),-55*math.cos(a)
            box(A,P+f"/Tick{i}",(x-.5,y-1,.01),(x+.5,y+1,.25),m["white"])
    # Blue registration line for the white pointer opposite the pocket.
    b("Index",(-3,-62,0),(3,-42,1),"blue")
    # The fork rests above a wear plate when shut. Its thin return arm
    # is vulnerable to a longitudinal stall against the pointer.
    b("WearPlate",(-17,-89,1),(17,-63,13.3),"navy")
    # A splash shield over the return conceals the rear gap until
    # the slide reaches the middle notch. The rails pass under it.
    b("ShieldFoot",(14,-79,13),(17,-65,26),"ivory")
    b("Shield",(-14,-79.5,23),(17,-64,26),"ivory")
    for i,a in enumerate((-2.,0.,2.)):
        box(A,P+f"/Gauge{i}",(a-.35,-54,1),(a+.35,-43,1.2),m["white"])


def rotary(A, parent, child, path, drag, limits=None):
    j = UsdPhysics.RevoluteJoint.Define(A.stage,path)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateAxisAttr("Z")
    j.CreateCollisionEnabledAttr(False)
    for p,q in ((j.CreateLocalPos0Attr(),j.CreateLocalRot0Attr()),
                (j.CreateLocalPos1Attr(),j.CreateLocalRot1Attr())):
        p.Set(Gf.Vec3f(0,0,0))
        q.Set(Gf.Quatf(1,0,0,0))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(0.)
    d.CreateDampingAttr(100.)
    d.CreateMaxForceAttr(drag)
    d.CreateTargetVelocityAttr(0.)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(360.)
    if limits:
        j.CreateLowerLimitAttr(limits[0])
        j.CreateUpperLimitAttr(limits[1])


def add_rotor(A,sp,m,pm):
    pos = (*sp["axis"],DECK)
    base = _fixed_base_articulation(A,ART,pos)
    P,H = PARTS["paddle"],PARTS["hub"]
    for p,mass,I in ((P,.18,.00024),(H,.075,.000035)):
        body = S.rigid(A,p,pos,0.,mass)
        ma = UsdPhysics.MassAPI(body)
        ma.CreateDiagonalInertiaAttr(Gf.Vec3f(I,I,I))
        ma.CreateCenterOfMassAttr(Gf.Vec3f(0,0,.014 if p==P else .033))
    rotary(A,base,P,ART+"/Bearing",.215)
    a = sp["play_deg"]*sp["split"]
    rotary(A,P,H,ART+"/Dogs",.005,(-a,sp["play_deg"]-a))
    def b(n,lo,hi,c="navy"):
        box(A,P+"/"+n,lo,hi,m[c],pm)
    A.make_collider(A.prism(P+"/Wheel",(0,0,.010),.026,.017,m["navy"],48),pm,.0003)
    # Only the raised tooth enters the two gates. The stem passes underneath.
    b("Pointer",(-52,-1.6,9),(-18,1.6,12),"white")
    b("Tooth",(-52,-1.6,11),(-50,1.6,19),"white")
    b("Back",(23,-19,1.6),(31,19,16))
    for i,s in enumerate((-1,1)):
        b(f"Vane{i}",(26,s*25.7-2,1.6),(49,s*25.7+2,16),"teal")
        b(f"Root{i}",(20,s*20-6,1.6),(30,s*20+6,16))
        b(f"Seat{i}",(29,s*17-6.2,1.6),(35,s*17+6.2,16),"teal")
    # Four recesses in the drive face. The two opposite ribs can carry torque together.
    A.make_collider(A.prism(H+"/Boss",(0,0,.022),.022,.006,m["gold"],40),pm,.0003)
    box(A,H+"/Core",(-8,-8,24),(8,8,43),m["gold"],pm)
    for i in range(4):
        p = H+f"/Quad{i}"
        A.xform(p,(0,0,0),90.*i)
        box(A,p+"/Rib",(4,4,24),(16,16,43),m["gold"],pm)
        box(A,p+"/End",(-6,20,24),(6,22,43),m["gold"],pm)
    box(A,H+"/Dot",(-1,-1,43),(1,1,43.2),m["navy"])
    # A projecting tab on one rib sweeps into a fixed end stop on the bezel.
    A.xform(H+"/Travel",(0,0,0),45.)
    box(A,H+"/Travel/Flag",(18.5,-1,42),(22,1,48.5),m["yellow"],pm)
    A.xform(ROOT+"/Bin/Stop",(0,0,0),sp["bumper_deg"])
    bumper = A.pmat("stop_pad",.45,.35)
    mat = PhysxSchema.PhysxMaterialAPI(bumper.GetPrim())
    mat.CreateCompliantContactStiffnessAttr(18000.)
    mat.CreateCompliantContactDampingAttr(30.)
    box(A,ROOT+"/Bin/Stop/Block",(19.5,-2,44.5),(25.5,2,49.5),m["red"],bumper)
    S.ring_colliders(A,ROOT+"/Bin/Bezel",(0,0),.0235,.026, .020,.049,pm,n=40,visual_mat=m["ivory"])


def add_stripper(A,sp,m,pm):
    x,y = sp["axis"]
    displacement = .001*sp["preload_N"]/4.
    pos = (x+.062+displacement,y,DECK)
    base = _fixed_base_articulation(A,PAD,pos)
    P = PARTS["stripper"]
    S.rigid(A,P,pos,0.,.065)
    box(A,P+"/Face",(0,-36,1),(5,36,18),m["gold"],pm)
    box(A,P+"/Flag",(1,-5,6),(4,5,19),m["red"],pm)
    box(A,P+"/Tab",(1,-4,4),(7,4,14),m["gold"],pm)
    # Flag on the near side passes through the inspection window.
    box(A,P+"/Stem",(1,-51,4),(6,-34,14),m["gold"],pm)
    box(A,P+"/Needle",(1,-52,4),(2,-48,24),m["red"],pm)
    B=ROOT+"/Bin"
    # The moving shutter uncovers the yellow warning at 2 mm compression.
    box(A,P+"/Shutter",(1,-61,25),(8,-49,26),m["navy"],pm)
    box(A,P+"/Linkage",(1,-52,23),(2,-49,26),m["red"],pm)
    box(A,P+"/Line",(1,-61,26),(2,-48,26.3),m["red"])
    box(A,B+"/Scale",(59,-63,0),(74,-53,24),m["navy"],pm)
    for i,c in enumerate(("white","yellow","red")):
        box(A,B+f"/Mark{i}",(63+2*i,-63,24),(64+2*i,-61,24.3),m[c])
    box(A,B+"/Warning",(65,-60,24),(67,-53,24.2),m["yellow"])
    jpath = _spring_slider(A,PAD+"/Spring",base,P,(1,0),.007,0.,4000.,pos)
    j = UsdPhysics.PrismaticJoint(A.stage.GetPrimAtPath(jpath))
    j.GetLowerLimitAttr().Set(-displacement)
    UsdPhysics.DriveAPI(j.GetPrim(),"linear").GetTargetPositionAttr().Set(-displacement)


def add_feed(A,sp,m,pm):
    P = PARTS["slide"]
    x,y = sp["axis"]
    t = sp["feed_x"]*1000
    S.rigid(A,P,(x,y,DECK),0.,.09)
    box(A,P+"/Blade",(-28,33,23),(28,68,26),m["green"],pm)
    # The hollow thumb bar runs on a narrow web. The two sides of the web
    # carry equal direct load and opposite reactions to an off-centre push.
    web = sp["web_x_mm"]
    box(A,P+"/Neck",(web-2,65.9,25),(web+2,68.1,54),m["green"],pm)
    box(A,P+"/Handle",(-19,63,52),(19,71,58),m["green"],pm)
    # Rounded thrust faces keep a flat service contact over the spine.
    hull(A,P+"/Rib",[(web+u,v,h) for u,v in
         ((-2,63.3),(-.55,62.4),(.55,62.4),(2,63.3),
          (2,70.7),(.55,71.6),(-.55,71.6),(-2,70.7))
         for h in (52,59)],m["ivory"],pm)
    A.xform(P+"/Bloom")
    for side in (-1,1):
        x0 = side*16
        box(A,P+f"/Cap{int(side>0)}",(x0-2.8,63,58),(x0+2.8,71,58.2),m["navy"])
        box(A,P+f"/Bloom/Cap{int(side>0)}",(x0-2.8,63,58.23),(x0+2.8,71,58.4),m["white"])
    UsdGeom.Imageable(A.stage.GetPrimAtPath(P+"/Bloom")).MakeInvisible()
    # Exposed end of the guide beneath the handle. Its two long sides
    # can be touched from either direction even with the slide shut.
    B = ROOT+"/Bin"
    box(A,B+"/GuideFoot",(-19,98,0),(19,119,6),m["teal"],pm)
    box(A,B+"/WebGuide",(web-2,77,5),(web+2,118,17),m["ivory"],pm)
    # Return yoke runs above the clear guide. Its fork approaches the
    # pointer from outside the swept circle and keys it before the snap.
    def arm(n,lo,hi,c="green"):
        box(A,P+"/"+n,lo,hi,m[c],pm)
    arm("Crosshead",(-76,34,23),(-27,38,26))
    arm("Return",(-76,-86,23),(-72,38,26))
    arm("Drop",(-76,-86,14),(-72,-81,24))
    arm("Flexure",(-73,-84.4,14),(-64,-82.6,19))
    arm("Tie",(-65,-86,14),(12,-81,19))
    # A wide bay between two short combs lets the tooth move sideways
    # at the intermediate detent. Raised ends are accessible as touch gauges.
    for i,d in enumerate((-1,1)):
        rail = d*10.5
        arm(f"Rail{i}",(rail-1.5,-82,14),(rail+1.5,-55.5,17))
        for n,a,lo,hi,h in (("Entry",sp["fork_mm"],-57.5,-55.5,23),
                           ("Inner",sp["rear_mm"],-78,-65,20)):
            edge = a + d*2.5
            arm(n+str(i),(min(edge,rail),lo,14),(max(edge,rail),hi,17),"gold")
            mid = a + d*5.
            arm(n+"Gauge"+str(i),(mid-2.5,lo,16),(mid+2.5,hi,h),"gold")
            # White stripes on the mating edges bracket each gap.
            w = edge + d*.32
            box(A,P+"/"+n+"Line"+str(i),(w-.28,lo,h),(w+.28,hi,h+.1),m["white"])
    B = ROOT+"/Bin"
    for i,s in enumerate((-1,1)):
        u = t+s*21.8
        box(A,B+f"/FeedWall{i}",(u-1,34,27),(u+1,58,54),m["glass"],pm)
        box(A,B+f"/FeedFoot{i}",(s*32-2,64,0),(s*32+2,84,53),m["ivory"],pm)
        box(A,B+f"/Track{i}",(s*30-1,64,20),(s*30+1,95,27),m["teal"],pm)
        box(A,B+f"/FeedBracket{i}",(u-1,55,31),(u+1,66,51),m["glass"],pm)
        box(A,B+f"/FeedEar{i}",(min(u,s*32)-1,64,32),(max(u,s*32)+1,68,51),m["ivory"],pm)
    for i,v in enumerate((34,56)):
        box(A,B+f"/FeedGuide{i}",(t-21.8,v-1,27),(t+21.8,v+1,54),m["glass"],pm)


def post_build(H,spec):
    # The slide's over-centre detent changes only the spring target.
    j = UsdPhysics.Joint.Define(H["stage"],MECH+"/Slide")
    j.GetBody1Rel().SetTargets([PARTS["slide"]])
    prim = j.GetPrim()
    for axis in ("transX","transZ","rotX","rotY","rotZ"):
        la = UsdPhysics.LimitAPI.Apply(prim,axis)
        la.CreateLowAttr(1.)
        la.CreateHighAttr(-1.)
    ly = UsdPhysics.LimitAPI.Apply(prim,"transY")
    ly.CreateLowAttr(0.)
    ly.CreateHighAttr(TRAVEL)
    d = UsdPhysics.DriveAPI.Apply(prim,"transY")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(2*spec["detent_N"]/(TRAVEL-CENTRE))
    d.CreateDampingAttr(9.)
    d.CreateTargetPositionAttr(0.)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(*spec["axis"],DECK))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.,0.,0.))
    j.CreateCollisionEnabledAttr(False)
    j.CreateJointEnabledAttr(True)
    return {"feed_slide":str(prim.GetPath())}


def add_ice(A,sp):
    """Faceted, wet crescents. A molded skirt below the waist leaves room at the drain."""
    x,y = sp["axis"]
    pm = A.pmat("wet",.068,.052,"min")
    for name in ("jam","reserve"):
        jam = name=="jam"
        p = PARTS[name]
        pos = (x+.045,y,DECK+.0091) if jam else (x+sp["feed_x"],y+.045,DECK+.0352)
        b = S.rigid(A,p,pos,0. if jam else 90.,.018 if jam else .013)
        ma = UsdPhysics.MassAPI(b)
        ma.CreateDiagonalInertiaAttr(Gf.Vec3f(6e-6,3e-6,7e-6))
        ma.CreateCenterOfMassAttr(Gf.Vec3f(0.,0.,0.))
        PhysxSchema.PhysxRigidBodyAPI(b).CreateEnableSpeculativeCCDAttr(True)
        frost = A.mat("Frost",(.60,.86,.98),.23)
        clear = A.mat("Glaze",(.37,.73,.91),.19)
        # Central facet with two lower bevels and a slippery taper above the waist.
        left,right = sp["cheeks_mm"] if jam else (8.,8.)
        profile = [(s*(reach-inset),z) for s,reach in ((-1,left),(1,right))
                   for inset,z in ((3.5,-9),(3.2,-5),(0,-3),(0,-1),(2.5,9))]
        hull(A,p+"/Waist",[(r,t,z) for r,z in profile for t in (-11,11)],frost,pm)
        for i,s in enumerate((-1,1)):
            end = 23 if jam else 18.6
            pts = [(r,t*s,z) for t,a,b,lo,hi in
                   [(10,-7,7,-6,8),(end-3,-10 if jam else -9,4,-8,7),(end,-9 if jam else -8,2,-5,5)]
                   for r in (a,b) for z in (lo,hi)]
            if jam:
                pts.extend([(-10,t*s,z) for t in (11,22.9) for z in (-6,5)])
            hull(A,p+f"/Wing{i}",pts,clear,pm)
            if jam:
                hull(A,p+f"/Lobe{i}",[(r,s*v,z) for r,v in ((1,11),(11.7,15.5),
                     (11.7,17.5),(1,21)) for z in (-6,3)],clear,pm)
            if jam and s==sp["side"]:
                tip = 17+sp["preload_N"]/4.
                t = sp["tail_mm"]
                hull(A,p+"/Burr",[(r,s*v,z) for r,v in ((10,15.5),(tip,t),(tip,t+1.65),(10,17.5))
                                    for z in (-6,3)],clear,pm)
        if jam:
            # Clear windows on both tip facets become opaque as the frost crazes.
            A.xform(p+"/Bloom")
            for side in (-1,1):
                v = side*15.5
                box(A,p+f"/Window{int(side>0)}",(-5,v-3,7.96),(2,v+3,8.16),
                    A.mat("IceWindow",(.08,.28,.43),.23))
                box(A,p+f"/Bloom/Tip{int(side>0)}",(-5,v-3,8.18),(2,v+3,8.34),
                    A.mat("IceBloom",(1.,1.,1.),.6))
            UsdGeom.Imageable(A.stage.GetPrimAtPath(p+"/Bloom")).MakeInvisible()
        A.prism(p+"/Bubble",(.001,.003,.00903),.0016,.0001,A.mat("Rime",(.88,.96,1.),.43),12)


def name_of(path):
    for token,key in (("/Bin/Stop/","stop"),("/Bin/Lip/","lip"),("/Bin/","bin"),("/Cup/","cup"),
                      ("/Dish/","dish"),("/Bench/","bench")):
        if token in path:
            return key
    return None


def yaw(q):
    w,x,y,z = q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))


def readings(env):
    x,y = env.spec["axis"]
    return dict(paddle_deg=round(yaw(env.part_state("paddle")["quat_wxyz"]),4),
                hub_deg=round(yaw(env.part_state("hub")["quat_wxyz"]),4),
                stripe_mm=round(1000*(env.part_state("stripper")["pos"][0]-x)-62,4),
                slide_mm=round(1000*(env.part_state("slide")["pos"][1]-y),4))


def on_contact_wants(n0,n1):
    return ((n0 in ("jam","slide") and n1.startswith(("tool:", "robot:")))
            or (n1=="slide" and n0.startswith("robot:")))


def on_contact(env,n0,n1,points,friction=()):
    # Tool names combine both fingers. Split the two contact patches at
    # the hand mid-plane before taking the norm of each jaw's net push.
    if n1 == "slide":
        n0,n1 = n1,n0
    if not hasattr(env,"_patches"):
        env._patches = {}
    paired = n1.startswith("tool:") and env.jaw_opening() is not None
    if paired:
        origin,q = env.hand_pose()
        w,x,y,z = q
        axis = (2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x))
    if n0 == "slide":
        centre = env.parts["slide"].get_world_pose()[0]
        web_x = float(centre[0]) + .001*env.spec["web_x_mm"]
        web_y = float(centre[1]) + .067
    for p,imp in points:
        if n0=="slide" and p[2]<DECK+.0265:  # exclude blade and yoke
            continue
        if n0 == "slide":
            # The contact hook sorts the names but passes the raw impulse on
            # collider 0. Every horizontal handle section contains the web axis.
            # Orient its surface normal into the section before summing moments.
            dx, dy = p[0]-web_x, p[1]-web_y
            normal = dx*imp[0] + dy*imp[1]
            if abs(imp[2]) > max(abs(imp[0]), abs(imp[1])):
                normal = (p[2]-DECK-.055)*imp[2]  # top or underside of the bar
            if normal > 0.:
                imp = tuple(-v for v in imp)
            moment = dx*imp[1] - dy*imp[0]
            env._web_impulse = getattr(env,"_web_impulse",0.) + moment
        side = paired and sum((p[i]-origin[i])*axis[i] for i in range(3))>0
        v = env._patches.setdefault((n0,n1,side),[0.,0.,0.])
        for i in range(3):
            v[i] += imp[i]


def stress_mark(env, part, load, limit):
    """Transient visible whitening. Use the same three readings as the break test."""
    if not hasattr(env, "_marks"):
        env._marks = {}
    history, until, lit = env._marks.get(part, ([], -1., False))
    history = (history + [load])[-3:]
    now = float(env.world.current_time)
    if len(history) == 3 and sorted(history)[1] >= .55 * limit:
        until = now + 2.
    visible = now <= until
    if visible != lit:
        film = UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS[part]+"/Bloom"))
        film.GetVisibilityAttr().Set("inherited" if visible else "invisible")
    env._marks[part] = (history, until, visible)
    return visible


def extra_state(env):
    d = readings(env)
    # Three spring wells, with crests halfway between neighbouring seats.
    mm = d["slide_mm"]
    target = 0. if mm < 500*CENTRE else CENTRE if mm < 500*(CENTRE+TRAVEL) else TRAVEL
    if target != getattr(env,"_seat",0.):
        path = MECH+"/Slide"
        drv = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path),"transY")
        drv.GetTargetPositionAttr().Set(target)
        env._seat = target
        if not hasattr(env,"_snaps"):
            env._snaps = []
        env._snaps.append(dict(t=float(env.world.current_time),joint=path,target=target))
        env.event("detent",seat_mm=1000*target,label="Feed slide detent")
    # contact_tick.net is force on the alphabetically first body, summed over 8 substeps.
    def push(body,axis,sign,ice):
        f = 0.
        for k in ice:
            pair = "|".join(sorted((k,body)))
            v = env.contact_tick.get(pair,{}).get("net",(0.,0.,0.))
            f += v[axis]*(1 if body<k else -1)
        return round(max(0.,sign*f/8),4)
    patches = getattr(env,"_patches",{})
    def load(body):
        return round(sum(math.hypot(*v)*30 for (k,_,_),v in patches.items() if k==body),4)
    key = env.contact_tick.get("paddle|slide",{}).get("net",(0.,0.,0.))
    d.update(grip_N=load("jam"),handle_N=load("slide"),fork_N=round(math.hypot(*key)/8,4))
    stop = env.contact_tick.get("hub|stop",{}).get("net",(0.,0.,0.))
    d["stop_N"] = round(math.hypot(*stop)/8,4)
    # Ligaments 4 mm apart react to the moment as a couple M / 4 mm.
    d["web_moment_Nmm"] = round(getattr(env, "_web_impulse", 0.) * 30000, 5)
    env._web_impulse = 0.
    d["web_N"] = round(d["handle_N"]*.5 + abs(d["web_moment_Nmm"])/4., 4)
    d["waist_white"] = stress_mark(env,"jam",d["grip_N"],env.spec["waist_limit_N"])
    d["cap_white"] = stress_mark(env,"slide",d["web_N"],env.spec["web_limit_N"])
    patches.clear()
    d.update(outward_N=push("stripper",0,1,("jam","reserve")),
             lip_N=push("lip",2,1,("jam",)),
             closing_N=push("slide",1,1,("jam","reserve")),seat_mm=1000*target)
    return d


def audit_extra(env):
    return {"declared_joint_changes":getattr(env,"_snaps",[])}


def privileged_observation(env):
    sp = env.spec
    objs = {}
    for k in PARTS:
        st = env.part_state(k)
        objs[k] = {v:np.round(st[v],6).tolist() for v in ("pos","quat_wxyz")}
    fx = dict(axis_xy=sp["axis"],deck_z=DECK,blue_deg=90.,dish_xy=sp["dish"],cup_xy=sp["cup"],
              feed_xy=[sp["axis"][0]+sp["feed_x"],sp["axis"][1]+.045],
              hub_top_z=DECK+.043,slide_top_z=DECK+.059,
              drive="Four radial sockets, radius 8..20 mm, width 8 mm, depth 18 mm. Zero along +X.",
              pocket="Local +x, centre at 45 mm. White pointer on opposite side. Forward CCW.",
              slide="Thumb bar 67 mm along +y when shut. Its rib follows the exposed guide. Stroke 24 mm.",
              jam="Height 18 mm, length 46 mm along local y. Uneven waist. Tail under hood.",
              **readings(env))
    # The privileged twin can inspect the same two visible surface colours.
    # Neither colour reports load, capacity or the location of the guide.
    for name,part in (("waist_white","jam"),("cap_white","slide")):
        film = UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS[part]+"/Bloom"))
        fx[name] = film.GetVisibilityAttr().Get() != "invisible"
    return {"objects":objs,"fixtures":fx}


def pip_focus(env):
    return np.array([*env.spec["axis"],DECK+.02])


def CAMERAS(spec):
    return {"overview":MAIN_CAM,
            "dial":((.44,-.018,1.31),(.44,0,1.00),34.),
            "well":((.54,-.03,1.175),(.485,0,1.005),44.),
            "waist":((.610,-.139,1.179),(.484,0,1.002),50.),
            "near":((.62,-.165,1.04),(.494,-.021,1.003),41.),
            "far":((.625,.154,1.045),(.49,.016,1.003),42.),
            "key":((spec["axis"][0],spec["axis"][1]-.070,1.188),
                   (spec["axis"][0],spec["axis"][1]-.066,1.005),49.),
            "handle":((.52,.37,1.29),(.44,.080,1.039),83.),
            "feed":((.355,.204,1.139),(.44,.058,1.022),36.),
            "outlet":((.28,-.29,.97),(.385,-.019,.93),36.)}


def add_lights(A, spec):
    rects = [("PanelA", (-0.3, 0.0, 2.9), (1.2, 0.6), 1600., 6200.), ("PanelB", (0.9, 0.0, 2.9), (1.2, 0.6), 1600., 6200.),
             ("KeyFront", (2.0, 0.9, 1.9), (1.2, 0.9), 700., 5600.), ("FillRight", (1.2, -1.6, 1.6), (0.9, 0.7), 350., 6500.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.95), dome=(HDRI, 600., 200.))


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



"""Training deblisterer. Dimensions on the drawings below are mm from the bench under the punch."""
import math
from statistics import median
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "dispense-the-blister-tablets"
TITLE = "Dispense tablets from a blister pack"
GOAL = "Press the two marked placebo tablets whole into their matching cups and return the cups and press to their marks."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .86
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.09, -.86, 1.56), (.36, .0, .97), 34.)
PIP_OFF = (.155, -.115, .153)
PIP_FOCAL = 43.
IK_SMOOTH = FAST_CONTACTS = True
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
DECLARED_JOINTS = [ROOT + "/Mech/"]
AMBER_N = .65
HALF_EDGE_N = 1.
# These events describe the contact record. They do not drive the mechanism.
LOAD_EVENTS = {"edges_N": ("ledge_breach", 2.), "face_N": ("face_breach", 30.),
               "web_N": ("web_breach", 13.), "cup_N": ("cup_breach", 16.),
               "inner_N": ("inner_breach", 4.)}
LOAD_ROUNDING_N = .0005
PITCH = {"blue": 32, "plain": 0, "coral": -32}
STOPS = [-48, -32, 0, 32]
SIDES = (("left", -1), ("right", 1))
PARTS = {k: ROOT + "/" + k for k in
         ["strip", "punch", "die", "left", "right", "cup_blue", "cup_coral"] +
         [p+k for k in PITCH for p in ("pill_", "dome_", "aft_", "fore_")]}
SEALABLE = dict.fromkeys(PARTS, False)


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    x, y = round(rng.uniform(.404, .431), 5), round(rng.uniform(.005, .039), 5)
    pockets = {}
    for k in PITCH:
        side = int(rng.choice([-1, 1]))
        at = side * rng.uniform(2.5, 3.25 if k=="plain" else 4.)
        # The folded rib can stay under the edge, or roll flat and let the tablet slide inward.
        pockets[k] = {"seat": at, "settled": at - side*rng.uniform(.15, .55),
                      "roll": side * (rng.uniform(3.4, 4.) if rng.random() < .5 else rng.uniform(-2.8, -1.85)),
                      "click": rng.uniform(3.04, 3.5), "tear": rng.uniform(12, 17)}
    nests = {k: [x + rng.uniform(.082, .103), y + s*rng.uniform(.092, .125), BT+.006]
             for k, s in zip(("blue", "coral"), (-1, 1))}
    # A folded backing can draw to either shoulder or tension symmetrically.
    for color in ("blue", "coral", "plain"):
        pocket = pockets[color]
        pocket["draw"] = float(rng.choice([-3.65, 0., 3.65]) + rng.uniform(-.25, .25))
    # A second pleat takes a permanent set when stretched. Its pull can
    # transfer to the other shoulder or to the centre of the backing.
    for pocket in pockets.values():
        seats = [a for a in (-3.65, 0., 3.65) if abs(a-pocket["draw"])>1.]
        pocket["set_draw"] = float(rng.choice(seats) + rng.uniform(-.25,.25))
        pocket["yield"] = rng.uniform(9.3,9.65)
    return {"task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BT,
            "robot_base": [0., 0., .872], "clear_top_z": 1.064, "origin": [x, y, BT],
            "nests": nests,
            "pockets_mm_N": pockets, "hidden": ["pockets_mm_N (seating, rib slip, click, elastic draw, crease yield, permanent draw and foil strength)"],
            "station": {"center_xy": [-.02, -.60], "top_z": 1.18, "opening": [.25, .15], "depth": .27}}


def workspace(spec):
    return {"x": [-.35, .95], "y": [-.80, .85], "z": [.86, 1.56]}


def CAMERAS(spec):
    return {"overview": MAIN_CAM,
            "plan": ((.427, .02, 1.50), (.427, .021, .957), 32.),
            "punch": ((.44, -.06, 1.24), (.418, .022, 1.005), 45.),
            # Look beneath the wrist. Frame the entire panel over the full datum range.
            "window": ((.3525, -.0901, 1.060), (.3525, -.090, .989), 10.5),
            "outlet": ((.662, .01, .926), (.416, .022, .915), 34.),
            "rack": ((.58, .014, 1.33), (.503, .02, .884), 23.)}


def m(v):
    return [float(x)*.001 for x in v]


def world(sp, v):
    return [a+b for a, b in zip(sp["origin"], m(v))]


def add_bench(A, spec, backdrop):
    P = ROOT + "/Bench"
    white = A.mat("Porcelain", (.76, .83, .84), .35)
    edge = A.mat("Edging", (.055, .17, .22), .4)
    steel = A.mat("Aluminium", (.49, .59, .64), .31, .65)
    A.collider_box(ROOT + "/Ground", (0, 0, -.025), (12, 12, .05), A.pmat("floor", .6, .5))
    A.box(P+"/Top", (.28, .085, BT-.018), (1.25, 1.15, .036), white, .006)
    A.collider_box(P+"/Col", (.28, .085, BT-.018), (1.25, 1.15, .036), A.pmat("top", .52, .42))
    A.box(P+"/Trim", (.28, .085, BT-.04), (1.24, 1.14, .015), edge)
    A.box(P+"/Riser", (0,0,BT+.006), (.24,.24,.012), steel)
    for i in range(4):
        A.box(P+f"/Leg{i}", ((-.29,.85)[i%2], (-.43,.6)[i//2], .41), (.065,.065,.82), steel)
    A.box("/World/Room/Floor", (0,0,-.007), (6,6,.014), A.mat("Linoleum", (.26,.37,.39)))
    if backdrop:
        A.box("/World/Room/Wall", (-1.22,0,1.6), (.12,6,3.2), white)
        A.box("/World/Room/Side", (0,1.5,1.6), (6,.12,3.2), white)
        for i in range(7):
            p = "/World/Room/Locker"+str(i)
            A.box(p+"Door", (-.95, i*.402-1.2, .47), (.42,.397,.94), edge, .01)
            A.box(p+"Handle", (-.73, i*.402-1.2, .78), (.03,.15,.022), steel)
        A.box("/World/Room/Counter", (-.94,0,.96), (.46,2.82,.04), white)
        for i in range(15):
            y = .14*i-1
            A.prism("/World/Room/Jar"+str(i), (-.96,y,1.06), .047,.16,white)
            A.prism("/World/Room/Lid"+str(i), (-.96,y,1.15), .044,.022,edge)


class Cell:
    def __init__(self, A, sp):
        self.A, self.sp = A, sp
        self.frame = ROOT + "/Fixture"
        A.xform(self.frame, sp["origin"])
        self.ink = A.mat("Ink", (.018,.037,.065), .42)
        self.mint = A.mat("Turquoise", (.026,.39,.39), .32)
        self.white = A.mat("Ceramic", (.86,.90,.88), .36)
        self.alu = A.mat("Aluminium", (.49,.59,.64), .31,.65)
        self.gold = A.mat("Brass", (.91,.53,.13), .34,.48)
        self.colors = {"blue": A.mat("Azure", (.026,.26,.94)), "plain": self.alu,
                       "coral": A.mat("Vermilion", (.96,.125,.065))}
        self.pm = A.pmat("finish", .37,.3)
        self.slip = A.pmat("coating", .055,.04,"min")
        self.rubber = A.pmat("grip", .85,.74)

    def body(self, name, c, mass, inertia=None, at=None):
        p = PARTS[name]
        bp = S.rigid(self.A, p, world(self.sp,c) if at is None else at, 0., mass)
        if inertia:
            ma = UsdPhysics.MassAPI(bp)
            ma.CreateDiagonalInertiaAttr(Gf.Vec3f(inertia, inertia, inertia))
            ma.CreateCenterOfMassAttr(Gf.Vec3f(0,0,0))
        return p

    def box(self, p, label, c, size, color, pm=None, bevel=.45):
        a = p + "/" + label
        self.A.box(a, m(c), m(size), color, bevel*.001)
        if pm is not False:
            self.A.collider_box(a+"Col", m(c), m(size), pm or self.pm, .00018)

    def disk(self, p, label, c, r, h, mat, pm=None):
        v = self.A.prism(p+"/"+label, m(c), r*.001, h*.001, mat, 32)
        if pm:
            self.A.make_collider(v, pm, .00015)

    def cups(self):
        # A square sample cup with a rolled bead and a recessed floor. Clear approach from +x.
        self.box(self.frame,"Plinth", (14,0,3), (264,328,6), self.mint, bevel=2)
        self.disk(self.frame,"Dock", (0,0,6.05), 27,.1,self.ink)
        self.disk(self.frame,"Target", (0,0,6.13), 23,.1,self.white)
        for k, loc in self.sp["nests"].items():
            p = self.frame+"/Rack"+k
            self.A.xform(p, np.subtract(loc,self.sp["origin"]))
            col = self.colors[k]
            self.box(p,"Base",(0,0,.025),(72,68,.05),self.ink,False)
            self.box(p,"Tag",(0,0,.1),(43,42,.08),col,False)
            for n,s in SIDES:
                self.box(p,n+"Rail",(0,s*29,18),(48,7,36),col,bevel=1.2)
                self.box(p,n+"End",(s*26,0,6),(4,50,12),self.alu)
            c = self.body("cup_"+k, (), .068, at=[*loc[:2],loc[2]+.0002])
            self.box(c,"Base",(0,0,2),(40,38,4),col,self.rubber,1)
            for n,s in SIDES:
                self.box(c,n+"Wall",(s*17,0,18.5),(6,28,29),col,self.rubber)
                self.box(c,n+"Grip",(0,s*16.5,17),(40,5,26),col,self.rubber)
                self.box(c,n+"Bead",(0,s*17.25,31.5),(40,6.5,3),self.white,self.rubber)
            self.disk(c,"Liner",(0,0,4.1),13,.2,self.ink)

    def frame_and_press(self):
        f, b = self.frame, self.box
        b(f,"Spine",(-45,0,60),(19,118,108),self.ink,bevel=3)
        b(f,"TrackPost",(-92,0,60),(12,24,110),self.ink)
        b(f,"TrackBracket",(-69,0,104),(40,20,11),self.alu)
        b(f,"DiePost",(0,134,67),(26,12,122),self.ink)
        b(f,"Saddle",(0,107,94),(56,50,8),self.mint)
        b(f,"WaySupport",(-12,-42,109),(66,8,4),self.alu)
        for n,s in SIDES:
            b(f,n+"Seat",(s*19,-42,110),(4,8,6),self.ink)
        b(f,"Column",(-45,-64,126),(19,14,70),self.ink)
        b(f,"Beam",(-45,-30,153),(19,74,16),self.mint)
        b(f,"Bridge",(-36,0,154),(32,34,15),self.mint)
        b(f,"Guard",(0,0,159),(14,22,26),self.alu)
        self.disk(f,"Sleeve",(0,0,172.6),6,1.2,self.ink,self.pm)
        for n,s in SIDES:
            b(f,n+"Cheek",(s*22,0,158),(6,24,28),self.mint)
            b(f,n+"Fence",(0,s*9,159),(40,6,26),self.mint)
            b(f,n+"Plate",(s*22,0,172.1),(5,14,.2),self.alu,False)
        p = self.body("punch", (0,0,126), .115, .00005)
        b(p,"Ram",(0,0,7.5),(32,9,5), self.alu)
        b(p,"Sole",(0,0,2.5),(19,9,5),self.alu)
        for n,s in SIDES:
            b(p,n+"Ear",(s*13,0,23),(8,8,26),self.gold)
        # Outlet leaves a full lateral lane under it for the jaws.
        b(f,"Carrier",(-26,0,85),(23,34,18),self.ink)
        for n,s in SIDES:
            b(f,n+"Tube",(s*15,0,86),(3,30,26),self.alu)
            b(f,n+"Lip",(0,s*13.5,86),(28,3,26),self.mint)

    def strip(self):
        p = self.body("strip",(0,-48,112), .31, .0015)
        b = self.box
        for n,s in SIDES:
            b(p,n+"Web",(s*14,0,4),(5,96,8),self.alu)
            b(p,n+"Edge",(s*15,0,8.2),(2,96,.4),self.mint,False)
            b(self.frame,n+"Way",(s*19,0,115),(4,198,4),self.ink)
        for i in range(4):
            b(p,"Rung"+str(i),(0,32*i-48,4),(23,6,8),self.alu)
        b(p,"Link",(-44,0,10),(61,9,4),self.gold)
        b(p,"Index",(-73,0,24),(10,9,28),self.gold)
        b(p,"Mark",(-73,0,38.1),(9,1,.2),self.ink,False)
        b(self.frame,"Track",(-92,-8,122),(14,118,14),self.ink)
        for i, v in enumerate(STOPS):
            b(self.frame,"Tick"+str(i),(-92,v,129.1),(12,2,.2),
              [self.white,self.colors["blue"],self.alu,self.colors["coral"]][i], False)
        for k, y in PITCH.items():
            for n,s in SIDES:
                b(p,k+n,(s*13.8,y,8.4),(4.3,19,.8),self.colors[k],False)
            self.pocket(k, y-48)

    def pocket(self, k, y):
        d = self.sp["pockets_mm_N"][k]
        # The lacquered foil bears at two bands, leaving the transverse edges unsupported.
        for side,s in (("fore_", -1), ("aft_", 1)):
            p = self.body(side+k, (0, y+s*5.15,111.74), .018, .000004)
            self.box(p,"Pad",(0,0,0),(22,2.7,.52),self.alu,self.slip)
        p = self.body("pill_"+k,(d["seat"],y,114.55),.009, .0000014)
        # Preserve the round perimeter through hull cooking. Its absolute tolerance
        # otherwise removes 24 of the 32 sides and lets a tablet on edge sink 0.53 mm.
        chalk = self.A.prism(p+"/Chalk", (0,0,0), .7, .5, self.white, 32)
        UsdGeom.XformCommonAPI(UsdGeom.Xformable(chalk)).SetScale(Gf.Vec3f(.01,.01,.01))
        self.A.make_collider(chalk,self.pm,.00015)
        PhysxSchema.PhysxRigidBodyAPI(self.A.stage.GetPrimAtPath(p)).CreateAngularDampingAttr(5.)
        self.disk(p,"Stamp",(0,0,2.51),3,.04,self.colors[k])
        p = self.body("dome_"+k,(0,y,121.8),.045,.000012)
        self.disk(p,"Skin",(0,0,0),11.25,4.4,self.colors[k],self.slip)
        self.A.prism(p+"/Frost", m((0,0,2.22)),.009,.00005,self.white,32)
        self.disk(p,"Spot",(0,0,2.27),4,.06,self.colors[k])

    def die(self):
        b = self.box
        p = self.body("die",(0,0,103),.26,.001)
        for n,s in SIDES:
            b(p,n+"Rail",(s*20,53,0),(6,134,6),self.alu)
            l = self.body(n,(0,0,108.4),.038,.000012)
            # Sectors of an 8.5 mm radius bore. The longitudinal relief clears both foil strips.
            for i in range(4):
                y0,y1 = -3.2+i*1.6, -1.6+i*1.6
                pts = [m((s*x,y,z)) for y in (y0,y1) for x in (math.sqrt(8.5**2-y*y),18) for z in (-2,2)]
                v = self.A.hull(l+"/Lip"+str(i), pts, self.gold)
                self.A.make_collider(v,self.slip,.00012)
        b(p,"Yoke",(0,116,0),(45,10,7),self.alu)
        b(p,"Stem",(0,116,19),(6,12,38),self.alu)
        b(p,"Tab",(0,116,41),(6,14,14),self.gold)
        b(p,"Rule",(0,116,48.2),(1,13,.4),self.ink,False)
        b(self.frame,"Dial",(0,134,132),(48,16,8),self.ink)
        for i in range(-7,8):
            b(self.frame,"Grad"+str(i),(i,132,136.1),(.38,10 if i%5==0 else 5,.2),self.white,False)

    def window(self):
        # Optical comparator. Only the graphics change, on a fixed solid panel.
        p = self.frame+"/Window"
        self.A.xform(p, m((-65,-112,129)))
        b = self.box
        b(self.frame,"PanelPost",(-65,-112,64),(22,22,116),self.ink)
        b(p,"Case",(0,0,-4),(82,64,8),self.ink,bevel=2)
        b(p,"Glass",(0,4,.12),(56,42,.24),self.mint,False)
        for i in range(-10,11):
            b(p,"Grad"+str(i),(2*i,-15,.36),(.42,6 if i%5==0 else 3,.24),self.white,False)
        glow = self.A.mat("Light",(.95,.92,.76),emissive=(.85,.77,.56))
        amber = self.A.mat("Amber",(1.,.29,.01),emissive=(2.,.48,.015))
        self.disk(p,"Circle",(0,4,.56),14,.25,glow)
        # The upper band images the registration mark on the second pleat.
        # The die hairline crosses both it and the live tablet centre.
        violet = self.A.mat("Violet",(.44,.035,.93),emissive=(.42,.015,1.5))
        b(p,"Fold",(0,21.3,.55),(4,5,.25),violet,False)
        self.disk(p,"Centre",(0,4,.74),2,.10,self.mint)
        b(p,"Line",(0,5,.9),(1.1,39,.2),self.ink,False)
        for n,s in SIDES:
            self.disk(p,"Off"+n,(s*34,4,.2),4,.3,self.alu)
            self.disk(p,"Flag"+n,(s*34,4,.6),4,.3,amber)
            b(p,"Half"+n,(s*34,-4,.6),(9,3,.3),amber,False)
        for i in range(31):
            b(p,"Scale"+str(i),(2*i-30,-24,.2),(.6,7 if i%5==0 else 4,.3),self.alu,False)
        b(p,"Needle",(0,-24,.6),(1.4,8,.4),amber,False)
        blue = self.A.mat("Tension",(.03,.52,1.),emissive=(.02,.65,2.))
        red = self.A.mat("Crease",(.91,.03,.11),emissive=(2.,.02,.06))
        self.disk(p,"Crease",(-13,28,.5),2.6,.3,red)
        self.disk(p,"Taut",(13,28,.5),2.6,.3,blue)
        b(p,"Snap",(0,28,.4),(14,3,.4),glow,False)


def build_scene(A, spec, backdrop=True):
    add_bench(A, spec, backdrop)
    c = Cell(A,spec)
    c.cups()
    c.frame_and_press()
    c.strip()
    c.die()
    c.window()
    return {"station": S.add_station(A,spec), "fixture": c.frame}


def post_build(H, spec):
    """D6 spring slides. Positions are rest datums, all axes in the bench frame."""
    stage = H["stage"]
    UsdGeom.Scope.Define(stage, ROOT+"/Mech")

    def slide(name, c, free, parent=None):
        j = UsdPhysics.Joint.Define(stage, ROOT+"/Mech/"+name)
        if parent:
            j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[parent])])
        j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
        j.CreateLocalPos0Attr(Gf.Vec3f(*(m(c) if parent else world(spec,c))))
        j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
        for r in (j.CreateLocalRot0Attr, j.CreateLocalRot1Attr):
            r(Gf.Quatf(1,0,0,0))
        prim = j.GetPrim()
        for ax in ("transX","transY","transZ","rotX","rotY","rotZ"):
            lim, drive = free.get(ax, ((1.,-1.),None))
            if lim:
                la = UsdPhysics.LimitAPI.Apply(prim, ax)
                la.CreateLowAttr(float(lim[0]))
                la.CreateHighAttr(float(lim[1]))
            if drive:
                k, d, target, cap = drive
                dr = UsdPhysics.DriveAPI.Apply(prim,ax)
                dr.CreateTypeAttr("force")
                dr.CreateStiffnessAttr(float(k))
                dr.CreateDampingAttr(float(d))
                dr.CreateTargetPositionAttr(float(target))
                dr.CreateMaxForceAttr(float(cap))
        PhysxSchema.PhysxJointAPI.Apply(prim)
        j.CreateCollisionEnabledAttr(False)
        j.CreateJointEnabledAttr(True)

    slide("strip",(0,0,112),{"transY": ((-.048,.032),(390,17,-.048,2.7))})
    slide("punch",(0,0,126),{"transZ": ((-.011,0),(260,12,.006,30))})
    slide("die",(0,0,103),{"transX": ((-.007,.007),(0,12000,0,3.6))})
    for n,s in SIDES:
        slide(n,(0,0,5.4),{"transZ": ((-.0016,0),(11600,21,.000034,50))},"die")
    for k,y in PITCH.items():
        d = spec["pockets_mm_N"][k]
        slide("dome_"+k,(0,y,9.8),{"transZ": ((-.007,0),(980,11,.00053,35)),
              "rotY": ((-4.,4.),(.011,.00022,0,.1))},"strip")
        slide("pill_"+k,(0,y,2.5),{"transZ": (None,None),
              "transX": (None,(2200,9,d["seat"]*.001,4.5)),
              "rotY": ((-4.,4.),(.007,.00015,0,.1))},"strip")
        for face,s in (("fore_",-1),("aft_",1)):
            slide(face+k,(0,y+5.15*s,-.26),{"transZ": ((-.005,0),(2500,9,.000076,30)),
                  "transY": (None,(4600,10,0,18))},"strip")
    return {"slides": [k for k in PARTS if not k.startswith("cup_")]}


def name_of(p):
    if "/Bench/" in p:
        return "bench"
    if "/Fixture/" in p:
        return "press_frame"
    return None


def grip_pair(a,b):
    # Pair names are sorted. A robot link sorts before the strip, a tool after it.
    if a.startswith(("robot:","tool:")):
        a,b = b,a
    if a in ("strip","cup_blue","cup_coral") and b.startswith(("robot:","tool:")):
        return a,b


def on_contact_wants(a,b):
    return grip_pair(a,b) is not None


def on_contact(env,a,b,points,friction=()):
    # The platform groups the two fingers under one tool name. Keep contact points
    # until the end of the sample so opposite finger resultants cannot cancel.
    pair = grip_pair(a,b)
    if pair is None:
        return
    if not hasattr(env,"_grip"):
        env._grip = {}
    env._grip.setdefault(pair,[]).extend(points)


def hand_loads(env):
    forces = dict(strip=0.,cup_blue=0.,cup_coral=0.)
    inner = dict(cup_blue=0.,cup_coral=0.)
    pairs = getattr(env,"_grip",{})
    if pairs:
        p,(w,x,y,z) = env.hand_pose()
        axis = np.array([2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)])
        for (part,link),points in pairs.items():
            sides = np.zeros((2,3))
            if part in inner:
                centre,(a,b,c,d) = env.parts[part].get_world_pose()
                # Rows transform world displacements and impulses to cup axes.
                plane = np.array([[1-2*(c*c+d*d),2*(b*c+a*d),2*(b*d-a*c)],
                                  [2*(b*c-a*d),1-2*(b*b+d*d),2*(c*d+a*b)]])
                up = np.cross(plane[0],plane[1])
                spread = np.zeros((2,3))
            for pos,imp in points:
                side = int(np.dot(pos-p,axis)>0)
                sides[side] += imp
                # Midway through the 4 mm base separates the inside floor from the underside.
                if (part in inner and up@(pos-centre)>.002
                        and max(abs(plane@(pos-centre)))<.015):
                    spread[side] += imp
            if part in inner:
                inner[part] += sum(math.hypot(*(plane@v)) for v in spread)*30
            if part=="strip":
                sides[:,2] = 0.
            forces[part] += sum(math.hypot(*v) for v in sides)*30
        pairs.clear()
    return {k:round(v,4) for k,v in forces.items()}, {k:round(v,4) for k,v in inner.items()}


def readouts(env, g):
    """The gauge is a display, independent of the dynamics. Sampling a blank slot blanks the image."""
    path = ROOT+"/Fixture/Window/"
    old = getattr(env,"_display",{})
    data = {"Circle": None if g["circle"] is None else 2*g["circle"], "Line": 2*g["die"],
            "Needle": min(30, round(2*g["scale"])-30), "Snap": 0 if g["clicked"] else None,
            "Taut": 0 if g["taut"] else None, "Crease": 0 if g["creased"] else None,
            **{"Flag"+n: 0 if g[n]>=AMBER_N else None for n,s in SIDES},
            **{"Half"+n: 0 if g[n]>=HALF_EDGE_N else None for n,s in SIDES}}
    data["Centre"] = data["Circle"]
    data["Fold"] = None if g["fold"] is None else 2*g["fold"]
    for name,v in data.items():
        if name in old and old[name] == v:
            continue
        p = env.stage.GetPrimAtPath(path+name)
        if v is None:
            UsdGeom.Imageable(p).MakeInvisible()
        else:
            UsdGeom.Imageable(p).MakeVisible()
            UsdGeom.XformCommonAPI(p).SetTranslate(Gf.Vec3d(.001*v,0,0))
    env._display = data


def record_breaches(env, row, reported):
    if len(env.trace) < 2:
        return
    window = (*env.trace[-2:], row)
    for field, (event, limit) in LOAD_EVENTS.items():
        if field in reported:
            continue
        for key in (["strip"] if field == "web_N" else sorted(row[field])):
            readings = [r[field] if field == "web_N" else r[field][key] for r in window]
            level = median(readings)
            if level <= limit + LOAD_ROUNDING_N:
                continue
            detail = {"part": key}
            if field in ("edges_N", "face_N"):
                pocket = key
                if field == "edges_N":
                    side = "left" if key.startswith("left") else "right"
                    pocket = key[len(side):]
                    detail["side"] = side
                detail.update(part="pill_"+pocket, pocket=pocket, foil_N=row["foil_N"][pocket],
                              opened=pocket in row["opened"])
            env.event(event, **detail, limit_N=limit, median_N=level, load_N=readings[-1])
            reported.add(field)
            break


def extra_state(env):
    st = getattr(env, "_press", None)
    if st is None:
        st = env._press = {"index":0, "creased":set(), "transferred":set(), "touch":set(), "taut":set(), "click":set(), "open":set(), "changes":[], "breaches":set()}
    def change(name,axis,value,attr="targetPosition"):
        path = ROOT+"/Mech/"+name
        p = env.stage.GetPrimAtPath(path)
        if axis:
            dr = UsdPhysics.DriveAPI(p, axis)
            (dr.GetTargetPositionAttr() if attr=="targetPosition" else dr.GetStiffnessAttr()).Set(float(value))
        else:
            UsdPhysics.Joint(p).GetJointEnabledAttr().Set(False)
        st["changes"].append({"joint":path,"change":f"{axis} {attr} -> {value}", "t":round(env.world.current_time,5)})

    def mm(name,i):
        return (float(env.parts[name].get_world_pose()[0][i])-env.spec["origin"][i])*1000

    def load(a,b,vertical=False):
        tick = env.contact_tick.get("|".join(sorted((a,b))))
        if not tick:
            return 0.
        return (abs(tick["net"][2]) if vertical else math.hypot(*tick["net"]))/8

    y = mm("strip",1)
    latched = min(range(len(STOPS)),key=lambda i:abs(y-STOPS[i]))
    if latched != st["index"]:
        st["index"] = latched
        change("strip","transY",STOPS[latched]*.001)
    d = mm("die",0)
    stroke = 126-mm("punch",2)
    face, foil, edges = {}, {}, {}
    g = {"circle": None, "fold": None, "die": round(d,2), "creased": False, "clicked": False, "taut": False, "scale":0., "left":0., "right":0.}
    for k,oy in PITCH.items():
        pill, dome = "pill_"+k, "dome_"+k
        pocket = env.spec["pockets_mm_N"][k]
        face[k] = round(load(pill,dome),4)
        foil[k] = round(sum(load(pill,side+k,True) for side in ("fore_", "aft_")),4)
        for n,s in SIDES:
            edges[n+k] = round(load(pill,n),4)
            g[n] = max(g[n],edges[n+k])
        g["scale"] += load("punch",dome,True)
        if k not in st["touch"] and face[k] > .85:
            st["touch"].add(k)
            change(pill,"transX",pocket["settled"]*.001)
            env.event("rib_seated", pocket=k)
        if k not in st["click"] and 121.8-mm(dome,2) >= pocket["click"]:
            st["click"].add(k)
            change(dome,"transZ",230,"stiffness")
            change(dome,"transZ",.0022)
            change(pill,"transX",pocket["roll"]*.001)
            env.event("dome_collapsed", pocket=k)
        # An elastic pleat pulls laterally when the foil stretches. Hysteresis
        # keeps the spring seat stable through the first small load fluctuations.
        if k in st["click"] and k not in st["open"]:
            if k not in st["taut"] and foil[k]>=4.8:
                st["taut"].add(k)
                seat = "set_draw" if k in st["transferred"] else "draw"
                change(pill,"transX",pocket[seat]*.001)
            elif k in st["taut"] and foil[k]<2.:
                st["taut"].remove(k)
                change(pill,"transX",pocket["roll"]*.001)
            # The first pleat takes a permanent crease. The old shoulder
            # still supports it until relief lets it roll free or continued
            # stretch pulls the slack out of the second pleat.
            if foil[k]>=pocket["yield"]:
                st["creased"].add(k)
            if (k in st["creased"] and k not in st["transferred"]
                    and (foil[k]<=6.6 or foil[k]>=10.9)):
                st["transferred"].add(k)
                if k in st["taut"]:
                    change(pill,"transX",pocket["set_draw"]*.001)
        if k not in st["open"] and foil[k] >= pocket["tear"]:
            st["open"].add(k)
            st["taut"].discard(k)
            change(pill,None,False,"jointEnabled")
            for side,s in (("fore_",-1),("aft_",1)):
                change(side+k,"transY",s*.0056)
            env.event("foil_open",pocket=k,load_N=foil[k])
        if abs(y+oy)<3:
            g["creased"] = k in st["creased"]
            g["taut"] = k in st["taut"]
            g["clicked"] = k in st["click"]
            if k in st["touch"] and mm(pill,2)>106:
                g["circle"] = round(mm(pill,0),2)
                if g["taut"]:
                    # Stretch exposes the tucked shoulder before it takes load.
                    # Resolve the print to one division, never the spring setting.
                    g["fold"] = round(pocket["set_draw"])
    g["scale"] = round(g["scale"],2)
    st["gauge"] = g
    readouts(env,g)
    loads, inner = hand_loads(env)
    web = loads.pop("strip")
    row = {"inner_N":inner,"cup_N":loads,"gauge":g,"foil_N":foil,"face_N":face,"edges_N":edges,"web_N":round(web,4),
           "strip_mm":round(y,4), "stroke_mm":round(stroke,4), "opened":sorted(st["open"])}
    record_breaches(env, row, st["breaches"])
    return row


def audit_extra(env):
    return {"declared_joint_changes":getattr(env,"_press",{}).get("changes",[])}


def privileged_observation(env):
    sp = env.spec
    st = getattr(env,"_press",{})
    g = st.get("gauge",{})
    panel = {k:g.get(k) for k in ("circle","die","scale","clicked","taut","creased")}
    for n,_ in SIDES:
        panel[n+"_amber"] = g.get(n,0)>=AMBER_N
        panel[n+"_half"] = g.get(n,0)>=HALF_EDGE_N
    objs = {}
    for k in PARTS:
        if k.startswith("pill_") and k[5:] not in st.get("open",set()):
            continue
        a = env.part_state(k)
        objs[k] = {p:np.round(a[p],6).tolist() for p in ("pos","quat_wxyz")}
    return {"objects":objs,"fixtures":{"origin":sp["origin"],"nests":sp["nests"],
        "gauge_mm_N":panel,"index_marks_mm":STOPS,"pitch_mm":PITCH,
        "cup_mm":{"outer":[40,38,33],"bead_width":41,"bead_bottom":30,"well_width":51,"inside":[28,28,29]},
        "punch_mm":{"ears_x":[-13,13],"ear_top":162,"guard_z":172,"window":[12,12]},
        "strip_lug_mm":[-73,0,150],"lug_size_mm":[10,9,28],"die_tab_mm":[0,116,151],
        "tab_size_mm":[6,14,14],"die_opening_mm":17,"tablet_mm":[14,5],
        "note":"Local mm from origin. Lug y follows strip, tab x follows die. Cup origin at bottom. Gauge shows the comparator."}}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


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



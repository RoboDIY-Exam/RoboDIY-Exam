"""Two-arm orthotics bench. Dimensions inside the jig builder are in mm."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)


TASK_ID = "set-the-knee-brace"
TITLE = "Set the stops of a knee brace"
GOAL = "Set the brace for a 20° to 80° demonstration arc and prove both stops under load."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .80
Z = .852
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True

MAIN_CAM = ((1.57, -.24, 2.12), (.28, -.025, .98), 27.)
PIP_OFF = (.045, .095, .23)
PIP_FOCAL = 35.
DOGS = ("extension", "flexion")
GUIDE_WARNING_N = 1.35
PARTS = {k: ROOT + "/" + k for k in ("upright", "rib", "cover", *DOGS, "ear0", "ear1", "tab0", "tab1", "meter0", "meter1")}
SEALABLE = dict.fromkeys(PARTS, False)
J = ROOT + "/Mech/"
DECLARED_JOINTS = [J]
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = IK_SMOOTH = True


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    end = int(rng.choice([0, 100]))
    bias = float(rng.uniform(70., 76.))
    play = (rng.choice([-1, 1], 2) * rng.uniform(2.2, 4., 2)).round(3).tolist()
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0., -.32, .812],
        "clear_top_z": 1.02, "xy": (rng.uniform(-.007, .007, 2) + [.423, .038]).round(5).tolist(),
        "end": end, "bias": bias, "rate": float(rng.uniform(.00156, .00192)), "play": play,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "entry": rng.choice([4.08, 4.94], 2).tolist(),
        "stroke": rng.choice([5.80, 6.66], 2).tolist(),
        "hidden": ["end", "bias", "rate", "play", "entry", "stroke"]
    }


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



def add_backdrop(A, spec):
    wall = A.mat("Plaster", (.8, .85, .86), .75)
    mint = A.mat("Mint", (.12, .44, .45), .55)
    P = "/World/Clinic"
    A.box(P+"/Floor", (0, 0, -.01), (7, 7, .02), A.mat("Linoleum", (.47, .55, .55)))
    A.box(P+"/Wall", (-1.05, 0, 1.8), (.10, 6, 3.6), wall)
    A.box(P+"/Rail", (-.98, 0, 1.15), (.06, 6, .16), mint)
    for i in range(7):
        y = (i-3)*.53
        A.box(P+f"/Cab{i}", (-.78, y, .46), (.44, .52, .92), wall, .008)
        A.box(P+f"/Door{i}", (-.55, y, .48), (.025, .505, .77), mint, .006)
        A.box(P+f"/Pull{i}", (-.52, y, .8), (.04, .16, .018), wall)
    return {"room": "orthotics"}


def add_bench(A, spec):
    """Orthotics bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.56, .68, .72), .52, .14)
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


def post_build(H, spec):
    from robodiy_sim import bimanual as BIM
    return dict(BIM.add_second_arm(H, spec, None))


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


def xyz(p):
    return tuple(float(x)*.001 for x in p)


def polar(a, r, z):
    a = math.radians(a)
    return (r*math.cos(a), r*math.sin(a), z)


def drive(joint, axis, stiffness, damping, target):
    d = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), axis)
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(float(stiffness))
    d.CreateDampingAttr(float(damping))
    d.CreateTargetPositionAttr(float(target))
    return d


def hinge(A, name, pivot, limits, spring, parent=None, axis="Z", anchor=(0,0,0)):
    j = UsdPhysics.RevoluteJoint.Define(A.stage, J+name)
    if parent:
        j.CreateBody0Rel().SetTargets([PARTS[parent]])
    j.CreateBody1Rel().SetTargets([PARTS[name]])
    j.CreateAxisAttr(axis)
    j.CreateCollisionEnabledAttr(False)
    j.CreateLocalPos0Attr(Gf.Vec3f(*pivot))
    j.CreateLocalPos1Attr(Gf.Vec3f(*anchor))
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    drive(j, "angular", *spring)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())


def slide_turn(A, name, origin, yaw, limits, stroke):
    # Coaxial D6, with the twist axis X mapped onto the vertical spindle.
    j = UsdPhysics.Joint.Define(A.stage, J+name)
    j.GetBody1Rel().SetTargets([PARTS[name]])
    p = j.GetPrim()
    for ax, (lo, hi) in dict(transY=(1,-1), transZ=(1,-1), rotY=(1,-1), rotZ=(1,-1),
                             transX=(0., stroke*.001), rotX=limits).items():
        l = UsdPhysics.LimitAPI.Apply(p, ax)
        l.CreateLowAttr(float(lo))
        l.CreateHighAttr(float(hi))
    drive(j, "transX", 240, 6, -.001)
    drive(j, "rotX", 0, .00022, 0)
    h = math.radians(yaw)/2
    q = Gf.Quatf(.70710678, 0, -.70710678, 0)
    j.CreateLocalPos0Attr(Gf.Vec3f(*origin))
    j.CreateLocalRot0Attr(Gf.Quatf(math.cos(h), 0, 0, math.sin(h))*q)
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr(q)
    j.CreateCollisionEnabledAttr(False)
    PhysxSchema.PhysxJointAPI.Apply(p)


class Jig:
    def __init__(self, A, sp):
        self.A, self.sp = A, sp
        self.o = (*sp["xy"], Z)
        self.base = ROOT + "/Jig"
        A.xform(self.base, self.o)
        UsdGeom.Scope.Define(A.stage, ROOT+"/Mech")
        self.pm = A.pmat("Slide", .11, .08, combine="min")
        self.ink = A.mat("Graphite", (.022, .042, .064), .42)
        self.steel = A.mat("Satin", (.51, .6, .66), .34, .62)
        self.frost = A.mat("Frost", (.77, .86, .88), .34, .12)
        # Clear acrylic has a visible rim and printed marks. Render the sight
        # areas optically clear, including for the depth cameras.
        self.glass = None
        self.edge = A.mat("AcrylicEdge", (.22, .57, .65), .3, .3)
        self.white = A.mat("White", (.99, .99, .98), .45)
        self.teal = A.mat("Marine", (.015, .26, .32), .46)
        self.gold = A.mat("Yellow", (1., .74, .012), .45, emissive=(.36,.21,0.))
        self.orange = A.mat("Mandarin", (.96, .15, .016), .45, emissive=(.12,.02,0.))
        self.lime = A.mat("Proof", (.03, .73, .23), .42, emissive=(.01,.12,.03))
        self.colors = [A.mat("Blue", (.018, .32, .96), emissive=(0.,.04,.18)), self.orange]

    def body(self, name, yaw, mass, inertia, pivot=None, com=(0,0,0)):
        p = S.rigid(self.A, PARTS[name], pivot or self.o, yaw, mass)
        ma = UsdPhysics.MassAPI(p)
        ma.CreateDiagonalInertiaAttr(Gf.Vec3f(*([inertia]*3)))
        ma.CreateCenterOfMassAttr(Gf.Vec3f(*xyz(com)))
        return PARTS[name]

    def block(self, path, pos, size, mat, solid=True, angle=0):
        if angle:
            self.A.xform(path, (0,0,0), angle)
            path += "/Block"
        if mat is not None:
            self.A.box(path, xyz(pos), xyz(size), mat, .00035)
        if solid:
            self.A.collider_box(path+"Col", xyz(pos), xyz(size), self.pm, .00018)

    def wedge(self, path, radii, levels, mat, solid=True, dy=0):
        pts = []
        for z, lo, hi in levels:
            for a in (lo, hi):
                for r in radii:
                    x, y, _ = polar(a, r, z)
                    pts.append(xyz((x, y+dy, z)))
        p = self.A.hull(path, pts, mat)
        if solid:
            self.A.make_collider(p, self.pm, .00012)
            if mat is None:
                UsdGeom.Imageable(p).MakeInvisible()

    def arc(self, path, r0, r1, z0, z1, lo, hi, mat, solid=True, dy=0, step=5):
        n = math.ceil((hi-lo)/step)
        for i in range(n):
            l = lo+(hi-lo)*i/n
            h = lo+(hi-lo)*(i+1)/n
            self.wedge(path+str(i), (r0,r1), [(z0,l,h),(z1,l,h)], mat, solid, dy)

    def number(self, path, value, at, size, mat):
        """Printed segmented numerals on the scale, seen from the foot end."""
        x,y,z = at
        text = str(value)
        bars = [(0,1,1),(.5,.5,0),(.5,-.5,0),(0,-1,1),(-.5,-.5,0),(-.5,.5,0),(0,0,1)]
        for i,digit in enumerate(text):
            for k in {"0":"012345","1":"12","2":"01643","8":"0123456"}[digit]:
                dx,dy,flat = bars[int(k)]
                dx += 1.6*(i-.5*(len(text)-1))
                w,h = (1,.19) if flat else (.19,1.)
                self.block(path+f"N{i}_{k}", (x+size*dx,y+size*dy,z), (size*w,size*h,.15),mat,False)

    def lower(self):
        b, a, sp = self.base, self.A, self.sp
        self.block(b+"/Plinth", (0,-48,-40), (408,388,24), self.teal)
        self.block(b+"/Deck", (0,-48,-27), (402,382,2), self.frost)
        self.block(b+"/Thigh", (0,140,-18), (26,182,10), self.steel)
        self.block(b+"/Cuff", (0,191,-7), (126,57,18), self.ink)
        self.block(b+"/Strap", (0,191,4), (132,32,5), self.teal)
        for s in (-1, 1):
            self.block(b+f"/Clamp{s+1}", (s*23,119,-8), (17,32,34), self.ink)
        angle = sp["end"]-50
        u = self.body("upright", angle, .24, .0034, com=(0,-66,-17))
        self.block(u+"/Shin", (0,-70,-19), (22,208,9), self.steel)
        self.block(u+"/Face", (0,-102,-14), (10,120,2), self.teal)
        self.block(u+"/Index", (0,-161,-12), (21,18,2), self.orange)
        for i in (-1,1):
            self.block(u+f"/Edge{i}", (i*5,-161,-10.9), (1.3,18,.2), self.white,False)
        self.wedge(u+"/Sector", (26,34), [(-16,86,94),(3,86,94)], self.steel)
        k = sp["rate"]
        hinge(a, "upright", self.o, (-54,54), (k, .00105, angle+math.copysign(sp["bias"], angle)))
        # Spring blade on the jig gives the operator a compliant torque input.
        r = self.body("rib", angle, .067, .0018, com=(0,-115,-7))
        self.block(r+"/Leaf", (0,-103,-7), (5,179,6), self.ink)
        self.block(r+"/Blade", (0,-190,4), (6,5,18), self.gold)
        hinge(a, "rib", (0,0,0), (-16,16), (.048,.00045,0), "upright")
        self.arc(b+"/Screen", 68,186,-1,17,203,337,self.glass,step=5)
        self.arc(b+"/Binding", 69,72,16,17.3,203,337,self.edge,False)
        for a in (203.5,336.5):
            self.block(b+f"/Edge{a}", (127,0,8), (118,2,18),self.edge,False,a)
        self.arc(b+"/Inner", 178,186,17,24,203,337,self.ink)
        self.arc(b+"/Outer", 194,205,-23,24,203,337,self.teal)
        self.arc(b+"/Brow", 13,71,11,19,180,360,self.ink,step=10)
        for t in range(0,101,2):
            self.block(b+f"/Scale{t}", (168,0,17.4), (10 if t%10==0 else 4,1.15,.6),
                       self.lime if t in (20,80) else self.ink, False, 220+t)
        for t in (0,20,80,100):
            self.number(b+f"/Arc{t}",t,polar(220+t,199.5,24.12),3.3,self.white)
        self.A.prism(b+"/Hub", (0,0,.012), .024, .017, self.teal, 64)
        self.block(b+"/Boss", (0,0,13), (32,32,14), self.teal)
        self.A.prism(b+"/Bolt", (0,0,.021), .008, .003, self.steel, 6)

    def stops(self):
        b = self.base
        for t in range(35,150,10):
            self.block(b+f"/Tooth{t}", (40,0,-2), (8,2.76,8), self.ink, angle=t)
            self.wedge(b+f"/ToothTip{t}", (36,44), [(1,t-1.93,t+1.93),(2,t-1.93,t+1.93),(3,t-1,t+1)], self.ink)
        self.arc(b+"/Bed", 35,46,-10,-5,27,153,self.steel)
        self.arc(b+"/Window", 24,49,16,20,18,162,self.glass)
        self.arc(b+"/Lens",24,26,19,20,18,162,self.edge,False)
        self.arc(b+"/Lip", 47,48.7,16,20,18,162,self.ink)
        # Opaque border over the cartridges. Keep the flags and teeth in view.
        self.arc(b+"/Border", 44,49,20,20.15,18,162,self.ink,False)
        self.arc(b+"/Bezel", 55,61.7,20.3,26.4,15,165,self.ink)
        self.arc(b+"/Rim", 68.3,79,-8,26.4,15,165,self.teal)
        for t in range(11):
            self.block(b+f"/Tick{t}", (73,0,26.6), (9,9 if t in (0,2,8,10) else 1.6,.36),
                       self.lime if t in (2,8) else self.white, False, 40+10*t)
        for t in (0,20,80,100):
            self.number(b+f"/Goal{t}",t,polar(40+t,74,26.92),2.25,self.ink)
        for i, name in enumerate(DOGS):
            s = 1-2*i
            a = 40+100*i
            d = self.body(name, a, .064, .00012)
            stroke = self.sp["stroke"][i]
            slide_turn(self.A, name, self.o, a, (0,32) if not i else (-32,0), stroke)
            # The shoulder slides out from under a short keeper before the
            # middle notch. The spindle clip then allows a second, higher lift.
            entry = self.sp["entry"][i]
            lo, hi = sorted((a-s*5, a+s*4))
            self.wedge(b+f"/Keeper{i}", (45,48), [(9+entry,lo,hi),(16,lo,hi)], self.steel)
            self.block(d+"/Tongue", (47.5,0,2.375), (2.2,1.5,7.25), self.frost)
            for j,(angle,limit) in enumerate(((6.4,entry),(15,stroke))):
                top = limit-2.05
                self.block(b+f"/Guide{i}_{j}", (47.5,0,(top-6)/2), (3,1.8,top+6),
                           self.gold, angle=a+s*angle)
            lo, hi = sorted((-s*13, -s*4))
            self.wedge(d+"/Anvil", (26,34), [(-6,lo,hi),(8,lo,hi)], self.steel)
            self.block(d+"/Key", (40,0,3.5), (6,2.86,5), self.colors[i])
            self.wedge(d+"/Tip", (37,43), [(0,-1.,1.),(1,-2.,2.),(2,-2.,2.)], self.colors[i])
            self.block(d+"/Shoulder", (39,0,7), (25,6,4), self.colors[i])
            self.block(d+"/Joint", (32,-s*3,7), (6,9,4), self.steel)
            self.block(d+"/Flag", (52,0,13.5), (4,6,13), self.colors[i])
            self.block(d+"/White", (52,0,19.2), (4.1,6.1,.8), self.white, False)
            self.block(d+"/Yellow", (52,0,18.7), (4.1,6.1,.6), self.gold, False)
            ear = "ear"+str(i)
            p = self.body(ear, a, .028, .000105)
            hinge(self.A, ear, (0,0,0), (-4.4,4.4), (.004,.00015,0), name)
            self.block(p+"/Link", (59,0,11), (15,4,4), self.colors[i])
            self.block(p+"/Stem", (65,0,17), (4,4,12), self.colors[i])
            # A rocking crosshead transmits a balanced lift. A one-sided pull tips it.
            tab = "tab"+str(i)
            p = self.body(tab, a, .014, .000003, com=(65,0,25))
            pin = (.065,0.,.025)
            hinge(self.A, tab, pin, (-44,44), (.000105,.000005,0), ear, "X", pin)
            self.block(p+"/Ear", (65,0,25), (5,13,4), self.colors[i])
            self.block(p+"/Line", (65,0,27.05), (4.8,1,.1), self.white, False)
            self.meter(i)

    def meter(self, i):
        x, y = 126-252*i, 55
        name = "meter"+str(i)
        o = (self.o[0]+x*.001, self.o[1]+y*.001, Z+.004)
        path = self.base+"/Dial"+str(i)
        self.A.xform(path, xyz((x,y,0)))
        self.block(path+"/Case", (0,0,-13), (75,72,26), self.ink)
        self.block(path+"/Key", (-20,-18,.2), (18,5,.3), self.colors[i],False)
        self.A.prism(path+"/LampRim", (.020,-.018,.0006), .006, .0012, self.steel)
        self.A.prism(path+"/LampOff", (.020,-.018,.0013), .005, .001, self.ink)
        amber = self.A.mat("GuideWarning", (1.,.40,.01), emissive=(3.,.85,.02))
        lens = self.A.prism(path+"/LampOn", (.020,-.018,.0019), .005, .001, amber)
        UsdGeom.Imageable(lens).MakeInvisible()
        self.block(path+"/Glass", (0,0,9), (75,72,3), self.glass)
        for j in (-1,1):
            self.block(path+f"/Side{j}", (j*36,0,5), (3,72,10), self.steel,False)
            self.block(path+f"/Edge{j}", (0,j*34.5,5), (69,3,10), self.steel,False)
        self.A.prism(path+"/Bearing",(0,0,.0055),.004,.002,self.steel,20)
        self.arc(path+"/Band", 23,31,.2,.6,30,45,self.lime,False)
        for t in range(11):
            self.block(path+f"/Mark{t}", (28,0,.8), (8 if t%2==0 else 4,1,.3), self.white, False, 90-7.5*t)
        p = self.body(name, 0, .01, .000015, o)
        self.block(p+"/Needle", (0,12,0), (1.6,31,1.6), self.colors[i])
        hinge(self.A, name, o, (-80,1), (.002,.00005,0))

    def lid(self):
        pivot = (self.o[0], self.o[1]-.018, Z+.033)
        p = self.body("cover", 0, .085, .00056, pivot, (0,60,0))
        UsdGeom.XformCommonAPI(self.A.stage.GetPrimAtPath(p)).SetRotate(Gf.Vec3f(88,0,0))
        hinge(self.A, "cover", pivot, (0,88), (.00145,.00072,90), axis="X")
        for i,s in enumerate((-1,1)):
            self.block(p+f"/Side{i}", (s*82,52,0), (7,108,6), self.teal)
            self.block(self.base+f"/Pivot{i}", (s*82,-18,1), (10,10,58), self.steel)
            # A lead-in ramp under each end of the bowed retainer.
            for n in range(12):
                pts = []
                for j in (n,n+1):
                    a = 25+70*i+5*j
                    relief = max(0., (abs(j-6)-4)*.85)
                    for r in (62,68):
                        x,y,_ = polar(a,r,0)
                        pts.extend([xyz((x,y+18,z)) for z in (-5.65+relief,0)])
                shoe = self.A.hull(p+f"/Shoe{i}_{n}",pts,self.frost)
                self.A.make_collider(shoe,self.pm,.00012)
            self.block(p+f"/Web{i}", (s*66,48,1), (32,8,4), self.teal)
        self.arc(p+"/Bridge", 60,72,0,4,23,157,self.teal,dy=18)
        self.block(p+"/Cross", (0,104,0), (171,10,7), self.teal)
        self.block(p+"/Catch", (0,104,3), (28,13,8), self.orange)
        self.block(p+"/Spine", (0,92,1), (8,20,4), self.teal)
        self.block(self.base+"/Latch", (0,86,7), (28,12,44), self.ink)


def add_task(A, spec):
    j = Jig(A, spec)
    j.lower()
    j.stops()
    j.lid()
    return PARTS


def name_of(path):
    if "/Jig/Keeper" in path:
        return "keeper"
    if "/Jig/Guide" in path:
        return "guide"
    if "/Jig/Tooth" in path:
        return "track"
    if "/Jig/" in path:
        return "jig"
    if "/Bench/" in path:
        return "bench"


def yaw(st):
    w,x,y,z = st["quat_wxyz"]
    return math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


def hand_pair(a,b):
    for part, hand in ((a,b),(b,a)):
        if part in ("rib","tab0","tab1","cover") and hand.startswith(("tool:", "robot:")):
            return part, hand


def on_contact_wants(a,b):
    return ("upright" in (a,b) and (a in DOGS or b in DOGS)) or bool(hand_pair(a,b))


def on_contact(env, a, b, points, friction=()):
    pair = hand_pair(a,b)
    if pair:
        # The platform names both jaws alike. Split the two bearing faces
        # before summing vectors so opposed pushes cannot cancel.
        part, hand = pair
        if not hasattr(env, "_faces"):
            env._faces = {}
        if part == "cover":
            # Separate jaws by the gripper's actual closing plane. Project
            # each contact onto the swinging crossbar to isolate the amber cap.
            arm = "left" if hand.startswith(("tool:L.", "robot:L.")) else "right"
            robot = env.robot if env.arm == arm else env.arms[arm]["robot"]
            center, (w,x,y,z) = robot.end_effector.get_world_pose()
            axis = (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x))
            lid = env.part_state("cover")
            w,x,y,z = lid["quat_wxyz"]
            c,s = 1-2*(x*x+y*y), 2*(w*x+y*z)
            for point, impulse in points:
                dx,dy,dz = (u-v for u,v in zip(point,lid["pos"]))
                side = sum((u-v)*k for u,v,k in zip(point,center,axis)) > 0
                cap = abs(dx)<=.014 and dy*c+dz*s>=.0975
                for region in (("cover","catch") if cap else ("cover",)):
                    v = env._faces.setdefault((region,hand,side), [0.,0.,0.])
                    for k in range(3):
                        v[k] += impulse[k]
            return
        x,y = env.spec["xy"]
        angle = math.radians(yaw(env.part_state(part)) - (90 if part=="rib" else 0))
        c,s = math.cos(angle), math.sin(angle)
        for (px,py,_), impulse in points:
            side = (py-y)*c > (px-x)*s
            v = env._faces.setdefault((part, hand, side), [0.,0.,0.])
            for k in range(3):
                v[k] += impulse[k]
        return
    if not hasattr(env, "_moments"):
        env._moments = [0.,0.]
    i = DOGS.index(a if a in DOGS else b)
    x,y = env.spec["xy"]
    for (px,py,_), (fx,fy,_) in points:
        env._moments[i] += (1 if a=="upright" else -1) * ((px-x)*fy-(py-y)*fx)


def read(env):
    s = env.part_state
    w,x,y,z = s("cover")["quat_wxyz"]
    deg = math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)))
    return {"arc": round(yaw(s("upright"))+50,3), "blade": round(yaw(s("rib"))+50,3),
            "lid": round(deg,3), "dogs": [round(yaw(s(k))-40,3) for k in DOGS],
            "lift": [round((float(s(k)["pos"][2])-Z)*1000,3) for k in DOGS],
            "index": [round(yaw(s("ear"+str(i)))-40,3) for i in range(2)],
            "scales": [round(-yaw(s("meter"+str(i)))/150,4) for i in range(2)]}


def stresses(env, st, loads):
    """Project the 8-step net pushes. Keep separate origins of a load separate."""
    faces = {"rib":0., "tab0":0., "tab1":0., "cover":0., "catch":0.}
    for (part, hand, side), impulse in getattr(env, "_faces", {}).items():
        faces[part] += math.hypot(*impulse)*30
    env._faces = {}
    values = []
    for i,name in enumerate(DOGS):
        ear = "ear"+str(i)
        pull = crush = side = guide = keeper = 0.
        a = math.radians(st["dogs"][i]+40)
        for pair, tick in env.contact_tick.items():
            names = pair.split("|")
            members = (name, ear, "tab"+str(i))
            if not any(k in members for k in names):
                continue
            left = names[0] in members
            other = names[int(left)]
            fx,fy,fz = (v*(.125 if left else -.125) for v in tick["net"])
            if other.startswith(("robot:", "tool:")):
                pull += max(fz,0.)
            if other == "keeper":
                keeper += math.hypot(fx,fy,fz)
            if other == "guide":
                guide += math.hypot(fx,fy,fz)
            if other == "cover":
                crush += max(-fz,0.)
            if other in ("track","upright","cover") or other.startswith(("robot:","tool:")):
                side = max(side, abs(fy*math.cos(a)-fx*math.sin(a)))
        h = st["lift"][i]
        values.append([round(pull,3) if loads[i]>.01 else 0.,
                       round(crush,3) if h>=2.5 else 0., round(side,3) if h>1. else 0.,
                       round(faces["tab"+str(i)],3), round(guide,3),
                       round(pull,3) if h >= env.spec["stroke"][i]-.10 else 0., round(keeper,3)])
    return values, {k+"_N":round(faces[k],3) for k in ("rib","cover","catch")}


def extra_state(env):
    st = read(env)
    if not hasattr(env, "_jig"):
        env._jig = {"raised":[False,False], "latched":False, "changes":[], "meter":[0.,0.],
                    "guide_lamp":[False,False], "lit_until":[-1.,-1.]}
    jig = env._jig

    def target(name, val):
        d = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(J+name), "angular")
        d.GetTargetPositionAttr().Set(float(val))

    def switch(name, val):
        target(name, val)
        jig["changes"].append({"joint":J+name, "target_deg":val, "t":round(float(env.world.current_time),4)})
        env.event("spring_change", joint=name, target_deg=val)

    loads = [round(abs(x)*30,5) for x in getattr(env, "_moments", [0.,0.])]
    env._moments = [0.,0.]
    for i,h in enumerate(st["lift"]):
        raised = jig["raised"][i]
        if (not raised and h>1.) or (raised and h<.35):
            jig["raised"][i] = not raised
            switch("ear"+str(i), 0 if raised else env.spec["play"][i])
        v = round(min(.52,loads[i]),3)
        if v != jig["meter"][i]:
            jig["meter"][i] = v
            target("meter"+str(i), -150*v)
    if not jig["latched"] and st["lid"]<10:
        jig["latched"] = True
        switch("cover", -8.)
    elif jig["latched"] and st["lid"]>16:
        jig["latched"] = False
        switch("cover", 90.)
    stress, hand = stresses(env, st, loads)
    now = float(env.world.current_time)
    for i, dog_stress in enumerate(stress):
        if dog_stress[4] >= GUIDE_WARNING_N:
            jig["lit_until"][i] = now + 1.
        lit = now < jig["lit_until"][i]
        if lit != jig["guide_lamp"][i]:
            lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + f"/Jig/Dial{i}/LampOn"))
            lamp.GetVisibilityAttr().Set(UsdGeom.Tokens.inherited if lit else UsdGeom.Tokens.invisible)
            jig["guide_lamp"][i] = lit
    return dict(st, torque=loads, stress=stress, **hand, guide_lamp=jig["guide_lamp"].copy(), spring_closed=jig["latched"],
                caught=jig["latched"] and st["lid"]<=.5)


def audit_extra(env):
    return {"declared_joint_changes":getattr(env, "_jig", {}).get("changes", []),
            "note":"Over-centre cover spring, ear take-up springs and contact-driven torque needles. No pose writes."}


def privileged_observation(env):
    obs = read(env)
    poses = {}
    for name in PARTS:
        st = env.part_state(name)
        poses[name] = {k:np.round(st[k],6).tolist() for k in ("pos","quat_wxyz")}
    return {"objects":poses, "fixtures":{"pivot":[*env.spec["xy"], Z], "worktop_z":BT, "dial":obs,
            "angle_convention":"deg CCW. Rib radius .190 at blade-140, ears radius .065 at index+40. Lift in mm, scales in N m.",
            "blade_mm":[6,5,18], "slot_radii_mm":[186,194], "slot_top_mm":24,
            "ear_mm":{"radial":5,"tangent":13,"stem":4,"underside":23,"top":27,"slot_radii":[61.7,68.3]},
            "cover_mm":{"hinge_yz":[-18,33],"catch_radius":104,"cross_section":[10,7]}}}


def pip_focus(env):
    return env.focus if env.focus is not None else np.array([*env.spec["xy"],Z+.018])


def CAMERAS(spec):
    return {"overview":MAIN_CAM,
            "jig":((.423,-.055,1.55),(.423,-.015,.85),29.),
            "hinge":((.423,.153,1.14),(.423,.084,.876),47.),
            "slot":((.423,-.074,1.35),(.423,-.10,.86),26.),
            "extension":((.616,.203,.953),(.461,.087,.873),67.),
            "flexion":((.227,.203,.953),(.385,.087,.873),67.),
            "flags":((.423,.036,1.052),(.423,.09,.871),52.),
            "blue_meter":((.549,.092,1.131),(.549,.093,.852),56.),
            "orange_meter":((.297,.092,1.131),(.297,.093,.852),56.),
            "gauges":((.423,.18,1.36),(.423,.09,.86),27.)}

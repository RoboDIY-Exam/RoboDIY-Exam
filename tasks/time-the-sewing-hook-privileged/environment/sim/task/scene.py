"""Hand timing stand. The crank and screw are turned through contact.
The cam, gear train, oblique split bush and indicators act through capped joint drives.
"""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "time-the-sewing-hook"
TITLE = "Time a sewing machine hook"
GOAL = "Reset the rotary hook timing and clearance after a needle strike, then prove the repair by hand."
LEVEL = "hard"
ROOT = S.ROOT
M = ROOT + "/Mech/"
F = ROOT + "/Head"
TOOL_NAMES = {"T00": "stock fingers"}
PARTS = {k: M + group + "/" + k for group, names in (
    ("Crank", ["wheel"]), ("Bush", ["screw"]), ("Rotor", ["shaft", "slide", "hook"]),
    ("Bar", ["crosshead", "needle"])) for k in names}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [M]
IK_SMOOTH = True
BENCH_Z = .86
AXLE = .936
TOP = .958
RIM = .995
HEAD = .939
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.22, -.94, 1.73), (.334, .005, 1.016), 29.)
PIP_OFF = (.083, -.154, .128)
PIP_FOCAL = 47.
HDRI = S.SKIES + "/Indoor/ZetoCG_com_WarehouseInterior2b.hdr"
SET = 180 + math.degrees(math.acos(.875))


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    def draw(a, b):
        return round(float(rng.uniform(a, b)), 6)
    def signed(a, b):
        return float(rng.choice([-1, 1])) * draw(a, b)
    x, y = draw(.447, .465), draw(-.074, -.058)
    crank = draw(114, 143)
    return {"task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z,
            "robot_base": [0., 0., .872], "clear_top_z": 1.076,
            "station": {"center_xy": [.12, -.60], "top_z": 1.16, "opening": [.25, .15], "depth": .27},
            "axis": [x, y, AXLE], "wheel": [x+.029, y+.211, TOP], "screw": [x+.121, y+.022, HEAD],
            "crank": crank, "rotor": 2*(crank-SET) + signed(11, 16),
            "gap": draw(1.38, 1.88), "play": draw(3, 8), "draw_deg": signed(2.35, 4),
            "draw_mm": signed(.21, .35), "wheel_drag": draw(.26, .42), "screw_drag": draw(.12, .2),
            "heel_drag": draw(.024, .044), "slide_drag": draw(.85, 1.35),
            "release_deg": draw(34,68), "seat_deg": draw(13,29), "knee_deg": draw(4,7),
            "hidden": ["release_deg", "seat_deg", "knee_deg", "play", "draw_deg", "draw_mm", "wheel_drag", "screw_drag", "heel_drag", "slide_drag"]}


def workspace(spec):
    return {"x": [-.35, .95], "y": [-.80, .85], "z": [.86, 1.56]}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _polyprism(A, path, poly, z0, z1, mat, pm=None, offset=.0004):
    h = A.hull(path, [[p[0], p[1], z] for z in (z0, z1) for p in poly], mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    return h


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


def add_backdrop(A, spec):
    """Visual-only tool room: grey epoxy floor, light walls, a blue CNC machining centre with a window behind the
    cell, tall SimReady storage cabinets, a tool trolley. No task collision."""
    P = "/World/Room"; info = {"props": []}
    floor = A.mat("EpoxyFloor", (.42, .45, .47), .35, .05)
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), floor, .001, 2.0)
    wall = S.textured(A, "ToolroomWall", S.GENERATED + "/wall_paint.png", rough=0.8, tint=(1.0, 1.0, 1.04))
    X0 = -1.45
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWallL", (0.4, 2.2, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWallR", (0.4, -2.2, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/Skirt", (X0 + 0.006, 0.0, 0.05), (0.012, 6.0, 0.10), A.mat("SkirtGrey", (.25, .27, .3), .6), .001)
    # CNC machining centre (visual): enclosure, window, control pendant, chip conveyor
    blue = A.mat("MachineBlue", (.06, .20, .42), .45, .2); grey = A.mat("MachineGrey", (.62, .64, .66), .4, .3)
    glass = A.mat("MachineGlass", (.25, .30, .33), .05, .0, opacity=0.35)
    mx, my = -0.95, 1.15
    A.box(P + "/CNC/Body", (mx, my, 1.05), (1.0, 1.6, 2.1), grey, .02)
    A.box(P + "/CNC/BlueBand", (mx + 0.502, my, 1.55), (0.01, 1.6, 0.25), blue, .003)
    A.box(P + "/CNC/Door", (mx + 0.505, my - 0.2, 1.0), (0.02, 0.9, 1.0), blue, .006)
    A.box(P + "/CNC/Window", (mx + 0.518, my - 0.2, 1.08), (0.006, 0.55, 0.55), glass, .002)
    A.box(P + "/CNC/Pendant", (mx + 0.56, my + 0.62, 1.35), (0.08, 0.30, 0.42), A.mat("PendantBlack", (.05, .05, .06), .5), .01)
    A.box(P + "/CNC/Screen", (mx + 0.602, my + 0.62, 1.42), (0.004, 0.24, 0.16), A.mat("ScreenGlow", (.1, .2, .3), .2, 0, emissive=(0.4, 1.2, 2.0)), .001)
    A.box(P + "/CNC/Conveyor", (mx + 0.25, my - 0.95, 0.35), (0.5, 0.3, 0.7), grey, .01)
    # tool trolley with tool holders (visual)
    tro = A.mat("TrolleyRed", (.6, .08, .06), .45, .2); chrome = A.mat("Chrome", (.8, .8, .82), .15, 1.)
    tx, ty = 1.15, 1.05
    A.box(P + "/Trolley/Body", (tx, ty, 0.45), (0.5, 0.8, 0.8), tro, .01)
    A.box(P + "/Trolley/Top", (tx, ty, 0.86), (0.52, 0.82, 0.02), A.mat("RubberTop", (.05, .05, .05), .9), .003)
    for k in range(6):
        A.prism(P + f"/Trolley/Holder{k}", (tx - 0.12 + 0.05 * (k % 3), ty - 0.2 + 0.25 * (k // 3), 0.93), 0.022, 0.12, A.mat("HolderBlack", (.06, .06, .07), .4, .5), 24)
    # SimReady cabinets / shelving (visual)
    for name, asset, xy, yaw in [("Shelving", "industrialsteelshelving_a08", (X0 + 0.35, -0.75), 90.0), ("ToteA", "tote_b02", (0.95, -1.85), 0.0),
                                 ("ToteB", "tote_b02", (1.30, -1.85), 0.0), ("Drum", "steeldrum_a03", (1.55, -1.45), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("PanelGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.3, 0.9):
        A.box(P + f"/Panel{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.05), (0.6, 0.6, 0.03), lamp, .003)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.42, .45, .47), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # setup bench: steel frame, beech worktop, robot riser
    beech = A.mat("Beech", (.62, .45, .28), .55)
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
    stand = Stand(A, spec)
    stand.frame()
    stand.wheel()
    stand.screw()
    stand.rotor()
    stand.bar()
    stand.scales()
    info["machine"] = F
    return info


def _hex12(af, e_ratio=0.99):
    """Hex outline with slightly truncated corners: 12 points CCW; flats perpendicular to local x."""
    Rr = af / math.sqrt(3); rho = Rr * e_ratio
    t = math.sqrt(max(rho ** 2 - (af / 2) ** 2, 0.0))
    pts = []
    for k in range(6):
        ph = math.radians(60 * k); n = np.array([math.cos(ph), math.sin(ph)]); tp = np.array([-n[1], n[0]])
        pts.append(af / 2 * n - t * tp); pts.append(af / 2 * n + t * tp)
    return pts


def add_lights(A, spec):
    rects = [("PanelA", (-0.3, 0.0, 2.9), (1.2, 0.6), 1600., 6200.), ("PanelB", (0.9, 0.0, 2.9), (1.2, 0.6), 1600., 6200.),
             ("KeyFront", (2.0, 0.9, 1.9), (1.2, 0.9), 700., 5600.), ("FillRight", (1.2, -1.6, 1.6), (0.9, 0.7), 350., 6500.)]
    x, y, z = spec["axis"]
    lights = S.add_rect_lights(A, rects, (0.45, 0.0, 0.95), dome=(HDRI, 600., 200.))
    lights["inspection"] = S.add_rect_lights(A, [
        ("BarLamp", (x+.04, y-.17, z+.072), (.12,.065), 54., 4700.),
        ("TopLamp", (x+.008,y+.102,1.35), (.24,.29), 175., 5000.)], (x,y,z+.023))
    for name,pos in [("Bore",spec["screw"]), ("Belt",spec["wheel"])]:
        xx,yy,zz = pos
        lights[name] = S.add_sphere_light(A, name, (xx,yy,zz+.084), .009, 9e4, 5000.)
    return lights


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def rise(deg):
    return 16 * (1 + math.cos(math.radians(deg)))


def joint(A, base, body, axis, angle, force, k, damping, limits, target=0., delta=(0., 0., 0.)):
    """Fixed-base bearing, slider or thread. All angular USD attributes use degrees."""
    angular = axis.isupper()
    cls = UsdPhysics.RevoluteJoint if angular else UsdPhysics.PrismaticJoint
    j = cls.Define(A.stage, body + "Drive")
    j.CreateBody0Rel().SetTargets([base])
    j.CreateBody1Rel().SetTargets([body])
    j.CreateAxisAttr(axis.upper())
    unit = [float(a == axis.upper()) for a in "XYZ"]
    q = Gf.Rotation(Gf.Vec3d(*unit), float(angle)).GetQuat()
    j.CreateLocalRot0Attr(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, delta)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular" if angular else "linear")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(float(k))
    d.CreateDampingAttr(float(damping))
    d.CreateMaxForceAttr(float(force))
    d.CreateTargetVelocityAttr(0.)
    d.CreateTargetPositionAttr(float(target))
    if angular:
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(540.)


def link(A, body, xyz, mass, inertia, yaw=0., roll=0.):
    prim = S.rigid(A, body, xyz, yaw, mass)
    if roll:
        UsdGeom.XformCommonAPI(prim).SetRotate(Gf.Vec3f(0., float(roll), 0.))
    mb = UsdPhysics.MassAPI(prim)
    mb.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
    mb.CreateDiagonalInertiaAttr(Gf.Vec3f(*([float(inertia)]*3)))
    mb.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))


class Stand:
    def __init__(self, A, sp):
        self.A, self.sp = A, sp
        self.x, self.y, self.z = sp["axis"]
        self.cast = A.mat("Enamel", (.037,.225,.222), .37, .22)
        self.dark = A.mat("Graphite", (.025,.038,.047), .4, .46)
        self.grey = A.mat("Nickel", (.51,.58,.62), .31, .72)
        self.red = A.mat("Vermilion", (.93,.058,.018), .42)
        self.gold = A.mat("Brass", (.88,.52,.09), .35, .5)
        self.white = A.mat("Ivory", (.89,.86,.72), .56)
        self.blue = A.mat("BlueMark", (.02,.55,.96), .42)
        self.green = A.mat("GreenMark", (.05,.76,.25), .5)
        self.pm = A.pmat("iron", .35, .3)
        self.oil = A.pmat("polished", .075, .055, "min")
        A.xform(F)

    def box(self, path, xyz, size, mat, pm=None):
        self.A.box(path, xyz, size, mat, min(.001, min(size)/7))
        if pm:
            self.A.collider_box(path+"Col", xyz, size, pm, .00005)

    def disc(self, path, xyz, r, h, mat, axis="Z", pm=None, n=36):
        p = self.A.prism(path, xyz, r, h, mat, n, axis=axis)
        if pm:
            self.A.make_collider(p, pm, .00005)

    def frame(self):
        x,y,z = self.x,self.y,self.z
        self.box(F+"/Bed", (x+.025,y+.091,.873), (.312,.40,.026), self.cast, self.pm)
        self.box(F+"/Lip", (x+.025,y+.091,.885), (.306,.394,.006), self.dark, self.pm)
        for i in range(4):
            self.disc(F+f"/Foot{i}", (x+.025+(-1)**i*.138,y+.091+(-1)**(i//2)*.178,.889), .006,.003,self.grey,n=6)
        self.box(F+"/DriveCase", (x+.029,y+.141,.914), (.136,.136,.052), self.cast, self.pm)
        self.box(F+"/Bridge", (x+.09,y+.063,.908), (.055,.106,.04), self.cast, self.pm)
        self.box(F+"/Headstock", (x,y+.057,.92), (.082,.032,.064), self.cast, self.pm)
        self.disc(F+"/Journal",(x,y+.043,z),.016,.007,self.gold,"Y",self.pm)
        # Cantilevered needle guide, clear of the rear heel access.
        self.box(F+"/Column",(x-.082,y-.006,.965),(.046,.045,.154),self.cast,self.pm)
        self.box(F+"/Arm",(x-.045,y-.005,1.033),(.07,.026,.025),self.cast,self.pm)
        S.ring_colliders(self.A,F+"/Guide",(x,y-.001),.005,.011,1.022,1.049,self.pm,24,visual_mat=self.dark)
        for j in range(4):
            self.box(F+f"/Vent{j}",(x-.082,y-.0287,.976+.007*j),(.030,.001,.002),self.dark)

    def wheel(self):
        A, sp = self.A, self.sp
        x,y,z = sp["wheel"]
        b = _fixed_base_articulation(A,M+"Crank",(x,y,z))
        w = PARTS["wheel"]
        link(A,w,(x,y,z),.32,.00036,yaw=sp["crank"])
        joint(A,b,w,"Z",sp["crank"],sp["wheel_drag"],0,100,(-7200,7200))
        self.disc(w+"/Web",(0,0,-.014),.045,.006,self.dark,pm=self.pm,n=48)
        # Eight radial mortises between the sectors of the rim.
        for i in range(8):
            pts = []
            for j in range(5):
                a = math.radians(45*i+10+6.25*j)
                for r in (.020,.044):
                    for dz in (-.011,0.):
                        pts.append((r*math.cos(a), r*math.sin(a), dz))
            A.make_collider(A.hull(w+f"/Land{i}",pts,self.grey),self.oil,.00005)
        S.ring_colliders(A,F+"/Guard",(x,y),.039,.058,z+.0015,z+.033,self.pm,48,visual_mat=self.cast)
        S.ring_colliders(A,F+"/Skirt",(x,y),.047,.058,z-.018,z+.0015,self.pm,48,visual_mat=self.cast)
        self.disc(F+"/Shield",(x,y,z+.0165),.025,.031,self.cast,pm=self.pm)
        self.disc(F+"/Axle",(x,y,z+.033),.011,.004,self.grey,pm=self.pm)
        for i in range(36):
            a=math.radians(10*i)
            P = F+f"/Dial{i}"
            A.xform(P,(x+.044*math.cos(a),y+.044*math.sin(a),z+.0332),10*i)
            self.box(P+"/Tick",(0,0,0),(.009 if i%9==0 else .004,.0014,.0004),
                     self.red if i==0 else self.white)
        self.box(w+"/Line",(.032,.007, .0002),(.011,.002,.0004),self.red)
        self.box(w+"/Index",(.032,-.007,.0002),(.011,.002,.0004),self.red)

    def screw(self):
        A, sp = self.A, self.sp
        x,y,z = sp["screw"]
        b = _fixed_base_articulation(A,M+"Bush",(x,y,z))
        w = PARTS["screw"]
        link(A,w,(x,y,z),.05,.000008,yaw=-72.)
        joint(A,b,w,"Z",-72.,sp["screw_drag"],0.,100.,(-99.,sp["release_deg"]+9.))
        self.disc(F+"/Boss",(x,y,(.888+z-.008)/2),.027,z-.008-.888,self.cast,pm=self.pm)
        S.ring_colliders(A,F+"/Recess",(x,y),.013,.027,z-.008,RIM,self.pm,40,visual_mat=self.dark)
        _polyprism(A,w+"/Hex",_hex12(.013),-.006,0.,self.gold,self.pm)
        self.disc(w+"/Spigot",(0,0,.005),.0026,.010,self.grey,pm=self.pm)
        self.box(w+"/Mark",(.0048,0,.00012),(.0025,.001,.00024),self.red)
        # The blue line is a repeatable loaded datum. The free angle is unmarked.
        for i in range(9):
            a = -72+10*i
            path = F+f"/BushTick{i}"
            A.xform(path,(x+.020*math.cos(math.radians(a)),y+.020*math.sin(math.radians(a)),RIM+.0002),a)
            self.box(path+"/Tick",(0,0,0),(.011 if i==0 else .006,.0015,.0004),self.blue if i==0 else self.white)

    def rotor(self):
        A, sp = self.A, self.sp
        x,y,z = sp["axis"]
        pos = (x,y+sp["gap"]*.001,z)
        b = _fixed_base_articulation(A,M+"Rotor",pos)
        shaft, slide, h = (PARTS[n] for n in ("shaft","slide","hook"))
        for body, mass, I in ((shaft,.16,.000036),(slide,.045,.000005),(h,.12,.000042)):
            link(A,body,pos,mass,I,roll=sp["rotor"])
        joint(A,b,shaft,"Y",sp["rotor"],.68,1.5,.006,(-14400,14400))
        joint(A,shaft,slide,"y",0.,75,2e6,320,(-.004,.003))
        joint(A,slide,h,"Y",0.,.48,1.2,.005,(-85,85))
        self.disc(shaft+"/Steel",(0,.018,0),.006,.033,self.grey,"Y",self.pm)
        self.disc(shaft+"/Index",(0,.001,0),.009,.002,self.dark,"Y",self.pm)
        self.box(shaft+"/Stripe",(0,-.00025,.005),(.0017,.0005,.007),self.blue)
        self.disc(slide+"/Bushing",(0,.022,0),.009,.018,self.gold,"Y",self.pm)
        self.disc(h+"/Drum",(0,.011,0),.018,.011,self.grey,"Y",self.oil)
        self.disc(h+"/Rim",(0,.019,0),.021,.005,self.dark,"Y",self.oil)
        # Ground leading edge at local (0,0,23) mm. The trailing web retreats from the scarf.
        outline = [(0,23),(-.7,23.52),(-5,23),(-11,20),(-14,15),(-9,12),(-6,19),(-1,22.1)]
        pts = [(u*.001,d*.001,v*.001) for u,v in outline for d in (0. if u>=-1 else 2.6,6.)]
        A.make_collider(A.hull(h+"/Beak",pts,self.gold),self.oil,.00005)
        self.box(h+"/Heel",(0,.027,.03),(.006,.006,.016),self.gold,self.oil)
        self.box(h+"/Root",(0,.023,.019),(.009,.010,.009),self.grey,self.oil)
        self.box(h+"/Balance",(0,.025,-.022),(.016,.009,.010),self.grey,self.oil)
        self.box(h+"/Witness",(0,.0239,.034),(.002,.0002,.007),self.red)
        # Service window side cheeks protect the heel and leave its two thrust faces exposed.
        for i in (-1,1):
            self.box(F+("/Left" if i<0 else "/Right"),(x+i*.048,y+.025,.936),(.012,.029,.096),self.cast,self.pm)
        self.box(F+"/ForeRail",(x,y+.013,z+.056),(.096,.003,.062),self.cast,self.pm)
        self.box(F+"/BackRail",(x,y+.045,z+.051),(.096,.008,.072),self.cast,self.pm)
        for i in (-1,1):
            self.box(F+("/PostL" if i<0 else "/PostR"),(x+i*.045,y+.025,z+.066),(.009,.036,.042),self.cast,self.pm)

    def bar(self):
        A, sp = self.A, self.sp
        x,y,z = sp["axis"]
        pos = (x,y,z+.016)
        b = _fixed_base_articulation(A,M+"Bar",pos)
        c,n = PARTS["crosshead"],PARTS["needle"]
        link(A,c,pos,.063,3e-5)
        link(A,n,pos,.037,1e-5)
        joint(A,b,c,"z",0,42,1e5,85,(-.001,.033),.001*rise(sp["crank"])+.981/1e5)
        joint(A,c,n,"y",0,50,8e3,24,(-.002,.002))
        self.disc(c+"/Rod",(0,-.001,.048),.003,.048,self.grey,pm=self.pm)
        self.box(c+"/Flag",(-.010,-.006,.034),(.020,.002,.00065),self.red)
        self.box(n+"/Scarf",(0,-.0011,.005),(.002,.0022,.005),self.grey,self.oil)
        self.box(n+"/Point",(0,-.0008,.00125),(.0016,.0018,.0025),self.grey,self.oil)
        self.box(n+"/Shank",(0,-.00085,.01575),(.0023,.0031,.0165),self.grey,self.oil)
        self.box(n+"/Eye",(0,-.00224,.003),(.00062,.0002,.00165),self.dark)

    def scales(self):
        # Mechanical indicators behind transparent covers. Their ribbons have no contact geometry.
        x,y,z = self.x,self.y,self.z
        u,v = x-.063,y-.078
        self.box(F+"/Meters",(u,v,.930),(.106,.019,.084),self.cast,self.pm)
        self.box(F+"/Panel",(u,v-.010,.930),(.100,.001,.078),self.white)
        # Clear protective pane. Model its collision and the four edges of its bezel.
        self.A.collider_box(F+"/Pane",(u,v-.016,.930),(.101,.001,.079),self.pm,.00005)
        for k in (-1,1):
            self.box(F+("/Upper" if k>0 else "/Lower"),(u,v-.013,.930+k*.040),(.106,.007,.003),self.dark)
            self.box(F+("/EdgeA" if k>0 else "/EdgeB"),(u+k*.052,v-.013,.930),(.003,.007,.082),self.dark)
        for name,level,step,num,band,ink in [
                ("Clearance",.959,.0036,20,(4,9),self.blue),
                ("Thrust",.944,.006,12,(5,7),self.red)]:
            start = u-.036
            self.box(F+"/"+name+"Band",(start+step*sum(band)/2,v-.0108,level),
                     ((band[1]-band[0])*step+.001,.0005,.008),self.green)
            for i in range(num+1):
                self.box(F+"/"+name+str(i),(start+i*step,v-.0112,level+.003),
                         (.00065,.0004,.008 if i%5==0 else .004),self.dark)
            self.pointer(name,(start,v-.012,level-.003),"x",(.0013,.0008,.010),ink)
        # Magnified last twelve degrees of unloading and four of clip travel.
        level = .929
        for i in range(17):
            ink = {0:self.red,2:self.gold,4:self.blue}.get(i,self.dark)
            self.box(F+f"/Release{i}",(start+.0045*i,v-.011,level+.002),
                     (.0018 if i<=4 and i%2==0 else .0006,.0005,.009 if i%2==0 else .005),ink)
        self.pointer("Release",(start,v-.012,level-.003),"x",(.0014,.0008,.008),self.red)
        for name,dx,level in [("Side",-.022,.914),("Tip",.022,.914),
                              ("Bearing",-.022,.899),("Heel",.022,.899)]:
            left = u+dx-.016
            for i in range(9):
                ink = {4:self.gold,8:self.red}.get(i,self.dark)
                self.box(F+f"/{name}{i}",(left+i*.004,v-.011,level+.002),
                         (.002 if i in (4,8) else .0007,.0005,.009 if i%4==0 else .004),ink)
            self.pointer(name,(left,v-.012,level-.003),"x",(.0014,.0008,.008),self.blue)
        # Vertical stud support tell-tale in the right margin.
        for i in range(9):
            ink = {4:self.gold,8:self.red}.get(i,self.dark)
            self.box(F+f"/Stud{i}",(u+.046,v-.011,.900+.004*i),
                     (.006 if i%4==0 else .003,.0005,.0015 if i in (4,8) else .0006),ink)
        self.pointer("Stud",(u+.043,v-.012,.900),"z",(.006,.0008,.0014),self.blue)
        self.box(F+"/Rule",(x-.026,y-.003,1.002),(.021,.003,.039),self.white,self.pm)
        for i in range(33):
            self.box(F+f"/Division{i}",(x-.020,y-.0047,.986+.001*i),(.009 if i%5==0 else .005,.0004,.00025),self.dark)
        self.pointer("Low",(x-.03,y-.0055,.986),"z",(.012,.0008,.0007),self.blue)

    def pointer(self,name,pos,axis,size,ink):
        root = M+name
        b = _fixed_base_articulation(self.A,root,pos)
        link(self.A,root+"/Flag",pos,.005,1e-7)
        joint(self.A,b,root+"/Flag",axis,0,30,20000,18,(-.005,.082))
        self.box(root+"/Flag/Stripe",(0,0,0),size,ink)


def CAMERAS(spec):
    return {"overview": MAIN_CAM,
            "plan": ((.488,.035,1.57),(.488,.034,.94),29.),
            "wheel": ((.486,.146,1.31),(.486,.145,.958),49.),
            "clamp": ((.577,-.043,1.235),(.577,-.044,.939),68.),
            "face": ((.456,-.30,.982),(.456,-.066,.976),58.),
            "scarf": ((.531,-.067,.966),(.456,-.067,.959),61.),
            "scales": ((.393,-.377,.930),(.393,-.155,.930),49.),
            "heel": ((.456,-.037,1.235),(.456,-.038,.968),78.)}


def pip_focus(env):
    return env.focus if env.focus is not None else np.asarray(env.spec["axis"])


def name_of(p):
    if "/Head/" in p:
        return "housing"
    if "/Bench/" in p:
        return "bench"
    return None


def wrap(a):
    return (a+180.)%360.-180.


def angle(s, axis):
    q = s["quat_wxyz"]
    return wrap(math.degrees(2*math.atan2(q[axis],q[0])))


def measurements(env):
    sp = env.spec
    _,y,z = sp["axis"]
    w,b,h,n,shaft = [env.part_state(k) for k in ("wheel","screw","hook","needle","shaft")]
    a = angle(h,2)
    return dict(crank=angle(w,3)%360., screw=angle(b,3), hook=a, shaft=angle(shaft,2),
                rise=(n["pos"][2]-z-.016)*1000, side=(n["pos"][1]-y)*1000,
                gap=(h["pos"][1]-n["pos"][1])*1000, point=23*math.sin(math.radians(a)))


def drive(env, key, kind, target, k=None, damping=None, cap=None):
    cache = env._timing["cache"]
    args = (round(target,8), k, damping, cap)
    if args == cache.get(key):
        return
    cache[key] = args
    path = PARTS[key] if key in PARTS else M+key+"/Flag"
    d = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path+"Drive"),kind)
    d.GetTargetPositionAttr().Set(float(target))
    if k is not None:
        d.GetStiffnessAttr().Set(float(k))
        d.GetDampingAttr().Set(float(damping))
        d.GetMaxForceAttr().Set(float(cap))


def on_contact_wants(a,b):
    return bool({"needle","hook","screw"} & {a,b})


def on_contact(env,a,b,points,friction=()):
    # The recorder groups both fingers under one name. Separate opposite loaded
    # faces before taking the net vector, so a squeeze does not disappear.
    st = getattr(env,"_timing",None)
    if not st:
        return
    def add(part, delta, imp):
        # Orient the normal outwards regardless of PhysX shape order.
        sign = 1 if sum(d*i for d,i in zip(delta,imp)) >= 0 else -1
        axis = max(range(len(imp)), key=lambda j: abs(imp[j]))
        key = (a,b,axis,imp[axis]*sign>0)
        net = st[part].setdefault(key,[0.]*len(imp))
        for j,i in enumerate(imp):
            net[j] += sign*i*30  # total impulse in the eight-step record interval
    if "screw" in (a,b) and env.jaw_opening() is not None:
        # The recorder merges finger bodies. Resolve the squeeze along hand Y.
        pos,(w,x,y,z) = env.hand_pose()
        axis = (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x))
        for p,imp in points:
            side = sum((q-r)*d for q,r,d in zip(p,pos,axis)) > 0
            key = (a,b,side)
            st["jaws"][key] = st["jaws"].get(key,0.) + 30*sum(i*d for i,d in zip(imp,axis))
    if "needle" in (a,b):
        x,y,z = env.part_state("needle")["pos"]
        for p,imp in points:
            add("needle",(p[0]-x,p[1]-y+.001),imp[:2])
    if "hook" in (a,b):
        h = env.part_state("hook")
        x,y,z = h["pos"]
        theta = math.radians(angle(h,2))
        c,s = math.cos(theta),math.sin(theta)
        for p,imp in points:
            dx,dy,dz = p[0]-x,p[1]-y,p[2]-z
            u,w = c*dx-s*dz,s*dx+c*dz
            local = (c*imp[0]-s*imp[2],imp[1],s*imp[0]+c*imp[2])
            if dy<.0065 and math.hypot(u,w)>.019:
                add("tip",(u+.005,dy-.003,w-.021),local)
            elif abs(u)<.0035 and .0235<dy<.0305 and w>.0235:
                add("heel",(u,dy-.027,w-.030),local)


def thrust(sp, screw, seated):
    """Cocked shoe after the strike. At release it centres on the spring stack.
    Both branches share the last 0.8 N, so reseating never jumps the load.
    """
    turn = screw + 72.
    travel = sp["release_deg"] - turn
    if travel <= .8:
        return max(0.,travel)
    if not seated:
        if turn <= 22.:
            return 28.8 - turn*(16.8/22.)
        return .8 + 11.2*(travel-.8)/(sp["release_deg"]-22.8)
    knee, seat = sp["knee_deg"], sp["seat_deg"]
    if travel <= knee:
        return travel
    if travel <= seat:
        return knee + (32.-knee)*(travel-knee)/(seat-knee)
    # Disc spring is flat. Only the much stiffer hub remains compliant.
    return 32. + 12.*(travel-seat)


def advance(env, dt):
    """Follow the measured input once per physics tick. Sample fast passages before decimation."""
    st = env._timing
    crank = angle(env.part_state("wheel"), 3) % 360.
    st["turn"] += wrap(crank - st["prev"])
    st["prev"] = crank
    # Input-referred play. On reversal the output rests on the last engaged flank.
    st["gear"] = min(st["turn"] + env.spec["play"], max(st["gear"], st["turn"]))
    drive(env, "shaft", "angular", 2*st["gear"])
    drive(env, "crosshead", "linear", .001*rise(crank) + .981/1e5)
    h = env.part_state("hook")
    a = angle(h, 2)
    n = env.part_state("needle")["pos"]
    lift = (n[2] - AXLE - .016)*1000
    gap = (h["pos"][1] - n[1])*1000
    prev = st["sample"]
    sample = (a, lift, gap, crank, st["turn"])
    if prev and -90 < prev[0] < 0 <= a < 90:
        f = -prev[0]/(a-prev[0])
        # Interpolate unwrapped wheel travel so 359° to 1° passes through top.
        travel = f*(st["turn"]-prev[4])
        st["passages"].append(dict(rise=round(prev[1]+f*(lift-prev[1]),6),
                                   gap=round(prev[2]+f*(gap-prev[2]),6),
                                   crank=round((prev[3]+travel)%360.,6),
                                   turn=round(prev[4]+travel,6)))
    st["sample"] = sample


def extra_state(env):
    sp = env.spec
    m = measurements(env)
    if not hasattr(env,"_timing"):
        env._timing = dict(prev=sp["crank"],turn=0.,gear=0.,locked=True,seated=False,jaws={},phase=0.,axial=0.,
                           low=32.,cache={},needle={},tip={},heel={},history={},peaks={},sample=None,passages=[])
        env.world.add_physics_callback("sewing_head", callback_fn=lambda dt: advance(env,dt))
    st = env._timing
    passages, st["passages"] = st["passages"], []
    load = thrust(sp,m["screw"],env._timing["seated"])
    over = m["screw"]+72.-sp["release_deg"]
    if load<.8 and st["locked"]:
        st["locked"] = False
        st["seated"] = True
        drive(env,"hook","angular",0,0,100,sp["heel_drag"])
        drive(env,"slide","linear",0,0,1e4,sp["slide_drag"])
        env.event("bush_open")
    elif load>=.8 and not st["locked"]:
        st["phase"] = wrap(m["hook"]-m["shaft"])+sp["draw_deg"]
        st["axial"] = (m["gap"]+m["side"]-sp["gap"]+sp["draw_mm"])*.001
        st["locked"] = True
        env.event("bush_gripped")
    if st["locked"]:
        # The initial datum includes full draw. The inclined pad unloads on the way out.
        compression = min(1.,max(0.,(load-.8)/23.2))-1.
        drive(env,"hook","angular",st["phase"]+compression*sp["draw_deg"],1.2,.005,.48)
        drive(env,"slide","linear",st["axial"]+compression*sp["draw_mm"]*.001,2e6,320,75)
    st["low"] = min(st["low"],m["rise"])
    drive(env,"Low","linear",.001*st["low"])
    drive(env,"Clearance","linear",.036*min(2,max(0,m["gap"])))
    drive(env,"Thrust","linear",.0012*min(60,load))
    drive(env,"Release","linear",.0045*min(16,max(0,4-over)))
    def push(body):
        return sum(round(math.hypot(*v["net"])/8,3) for k,v in env.contact_tick.items() if body in k.split("|"))
    grip = sum(abs(v) for v in st["jaws"].values())
    st["jaws"].clear()
    loads = {"bearing":push("wheel"), "stud":max(push("screw"),grip)}
    for part in ("needle","tip","heel"):
        loads[part] = sum(math.hypot(*f) for f in st[part].values())
        st[part].clear()
    # Tell-tales retain peak rolling medians even when the hand has withdrawn.
    for part,name,limit in (("needle","Side",4.),("tip","Tip",7.),("bearing","Bearing",6.),("heel","Heel",4.),
                            ("stud","Stud",18.)):
        buf = st["history"].setdefault(part,[])
        buf.append(loads[part])
        del buf[:-3]
        if len(buf)==3:
            st["peaks"][part] = max(st["peaks"].get(part,0.),sorted(buf)[1])
        drive(env,name,"linear",.032*min(1,st["peaks"].get(part,0.)/limit))
    return {**{k:round(v,6) for k,v in m.items()}, "turn":round(st["turn"],6),"low":round(st["low"],6),
            "passages":passages,"locked":st["locked"],"thrust":round(load,4),"overrun_deg":round(max(0.,over),5),
            "grip_N":round(grip,4), **{k+"_N":round(v,4) for k,v in loads.items()}}


def privileged_observation(env):
    sp = env.spec
    objs = {k: {p: np.round(a,7).tolist() for p,a in env.part_state(k).items()
                if p in ("pos","quat_wxyz")} for k in PARTS}
    objs["wheel"].update(mortises=8,pitch_radius_m=.032,half_angle_deg=10,depth_m=.011)
    objs["screw"].update(across_flats_m=.013,height_m=.006,pin_radius_m=.0026,pin_height_m=.010)
    objs["hook"].update(point_local_m=[0,0,.023],heel_center_local_m=[0,.027,.030],heel_size_m=[.006,.006,.016])
    objs["needle"].update(scarf_plane_local_y=0.,scarf_center_local_z=.005)
    m = measurements(env)
    m["thrust"] = round(thrust(sp,m["screw"],env._timing["seated"]),1)
    return {"objects":objs,"fixtures":{"axis":sp["axis"],"guard_z":TOP+.033,"guard_radii":[.025,.039],
            "clamp_rim_z":RIM,"clamp_bore_m":.026,"bar_zero_z":AXLE+.016,
            "scales":{k:round(v,5) for k,v in m.items()},
            "worktop_z":BENCH_Z,"robot_base_xyz":sp["robot_base"]}}

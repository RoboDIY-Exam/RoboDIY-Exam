"""A shucking block, paired scar springs and a peel-away oyster hinge. SI units."""
import math
import numpy as np
from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "open-and-plate-an-oyster"
TITLE = "Open and plate an oyster"
GOAL = "Serve the oyster loose and intact in its cupped lower shell, with the lid in the shell bin."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = FAST_CONTACTS = True
MAIN_CAM = ((1.18, -.72, 1.59), (.36, -.025, .925), 32.)
PIP_OFF = (0., -.165, .013)
PIP_FOCAL = 65.
PARTS = {k: ROOT + "/" + k.title() for k in ("cup", "lid", "meat", "upper", "lower")}
SEALABLE = dict.fromkeys(PARTS, False)
MECH = ROOT + "/Mech/"
DECLARED_JOINTS = [MECH]
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
B = .864


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    site = int(rng.integers(-1, 2)) * .010
    j = lambda s: round(float(rng.uniform(-s, s)), 5)
    x, y = .444 + j(.012), j(.014)
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT,
        "robot_base": [0., -.32, .812], "clear_top_z": 1.04,
        "arms": {"right": {"base": [0., -.32, .812], "station_key": "station"},
                 "left": {"base": [0., .32, .812], "station_key": "station_left"}},
        "block": [x, y, B], "bin": [x+.14, y, BT+.007],
        "plate": [.32+j(.02), -.195+j(.02), .84],
        "site": site, "shear": [3+j(1), 3+j(1)],
        "foot": float(rng.permutation([-.010, 0., .010])[0]),
        "lower_length": round(float(rng.uniform(.0018,.0075)), 5),
        "hidden": ["site", "shear", "foot", "lower_length"],
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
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
    p = "/World/Kitchen"
    wall = A.mat("Glaze", (.56,.72,.70), .32)
    steel = A.mat("Brushed", (.50,.53,.54), .37, .7)
    A.box(p+"/Floor", (0,0,-.01), (7,7,.02), A.mat("Stone", (.29,.32,.32), .6))
    A.box(p+"/Wall", (-1.13,0,1.5), (.1,7,3), wall)
    for i in range(9):
        A.box(p+f"/Grout{i}", (-1.079,0,.65+.15*i), (.003,6,.003), steel, .0005)
    for i in range(5):
        y = i*.55-1.1
        A.box(p+f"/Cabinet{i}", (-.89,y,1.98), (.39,.54,.68), A.mat("Ivory", (.92,.90,.81), .4), .006)
        A.box(p+f"/Handle{i}", (-.68,y+.17,1.78), (.03,.013,.17), steel)
    A.box(p+"/Counter", (-.805,0,.45), (.55,3.4,.9), steel)
    for i in range(10):
        A.prism(p+f"/Plates{i}", (-.8,.25,.909+i*.014), .138,.016,wall,48,r_top=.15)
    return {}


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf,  the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.48, .52, .53), .42, .65)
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
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    return {"overview": MAIN_CAM,
            "seam": ((.444,-.19,.893),(.444,-.025,.893), 65.),
            "ledge": ((.444,-.19,.905),(.444,-.025,.892), 65.),
            "block": ((.445,-.035,1.20),(.444,0,.88), 39.),
            "bill": ((.25,.18,.95),(.405,.03,.89), 56.),
            "service": ((.55,-.33,1.33),(.40,-.13,.84), 33.)}


def name_of(p):
    for k in ("Block", "Bin", "Plate", "Bench"):
        if "/"+k+"/" in p:
            return k.lower()


def box(A, path, center, size, mat, pm, r=.8):
    c, s = np.multiply(center,.001), np.multiply(size,.001)
    A.box(path, c, s, mat, min(r*.001, min(s)*.3))
    A.collider_box(path+"Col", c, s, pm, .0002)


def cradle(A, p, mat, pm):
    box(A,p+"/Base",(0,0,-40),(119,96,48),mat,pm,3)
    for i,x in enumerate((-43,0,43)):
        box(A,p+f"/Rail{i}",(x,0,-8),(18,73,16),mat,pm)
        for j,s in enumerate((-1,1)):
            box(A,p+f"/End{i}_{j}",(x,40.45 if s>0 else -49,-3),(14,4,23),mat,pm)
    # The heel of the blank slides under a wooden tooth. A hard lift
    # bears on this notch until the freed cup is slid toward the open side.
    box(A,p+"/Keeper",(-43,38.6,11.45),(8,8.4,5.9),mat,pm,.6)
    for i,s in enumerate((-1,1)):
        box(A,p+f"/Stop{i}",(s*56.35,0,-2),(4,44,26),mat,pm)


def shell_skin(A, p, mat, scale, z, height):
    # Fine fluting on the mantle.
    pts, faces = [], []
    n = 72
    for j in range(7):
        for i in range(n):
            a = i*2*math.pi/n
            r = scale*(1-.152*j)*(1+.026*math.cos(13*a)+.02*math.sin(7*a))
            pts.append([.052*r*math.cos(a)+.0016*j,
                        .037*r*math.sin(a)*(1-.15*math.cos(a)),
                        (z+height*(1-(1-j/6)**2)+.45*math.cos(13*a))*.001])
            if j:
                k = (j-1)*n+i
                b = (j-1)*n+(i+1)%n
                faces.append([k,b,b+n,k+n])
    faces.append(list(range(6*n,7*n)))
    A.mesh(p,pts,faces,mat,double=True)


def body(A, k, pos, mass, com, inertia):
    prim = S.rigid(A,PARTS[k],pos,0.,mass)
    m = UsdPhysics.MassAPI(prim)
    m.CreateCenterOfMassAttr(Gf.Vec3f(*com))
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))


def valve_rings(A,p):
    """Nested ridges share their inside edge, with a narrow pale growth line."""
    mats = [A.mat("Shale",(.28,.26,.21),.62), A.mat("Dun",(.47,.39,.28),.7),
            A.mat("Ash",(.36,.34,.30),.6), A.mat("RimWhite",(.78,.71,.57),.5)]
    n = 120
    ring = []
    for j in range(16):
        r = 1.-.060*j
        for u in range(n):
            a = 2*math.pi*u/n
            w = .02*math.cos(15*a+j*.17)+.012*math.sin(9*a)+.009*math.cos(22*a)
            x = .053*(r+w)*math.cos(a)+.021*(1-r)
            y = .038*(r+w)*math.sin(a)*(1-.15*math.cos(a))
            z = .004+.008*(1-r**1.6)+.00048*math.sin(15*a+j*.17)*r
            ring.append((x,y,z))
    for j in range(15):
        section = ring[n*j:n*(j+2)]
        faces = [[u,(u+1)%n,(u+1)%n+n,u+n] for u in range(n)]
        A.mesh(p+f"/Ring{j}",section,faces,mats[[0,1,2,1,0,2,1][j%7]],double=True)
        A.curve(p+f"/Line{j}",section[:n]+section[:1],.0006,mats[3])
    A.mesh(p+"/Tip",ring[-n:],[list(range(n))],mats[1],double=True)


def shell_bin(A,spec):
    p = ROOT+"/Bin"
    A.xform(p,spec["bin"])
    iron = A.mat("BinEnamel",(.075,.21,.23),.35,.25)
    rim = A.mat("BinTrim",(.61,.70,.65),.34,.65)
    pm = A.pmat("bin",.4,.33)
    box(A,p+"/Floor",(0,0,-3.5),(165,142,7),iron,pm,2)
    for i,s in enumerate((-1,1)):
        box(A,p+f"/Side{i}",(0,68.5*s,24),(165,5,48),iron,pm,2)
        box(A,p+f"/Rim{i}",(0,68.5*s,48),(165,5,2),rim,pm)
    box(A,p+"/End",(80,0,24),(5,136,48),iron,pm)
    box(A,p+"/Near",(-79,0,18),(4,135,36),iron,pm)


def serving_plate(A,spec):
    p = ROOT+"/Plate"
    A.xform(p,spec["plate"])
    white = A.mat("Porcelain",(.93,.97,.94),.22)
    blue = A.mat("Cobalt",(.05,.21,.54),.21)
    pm = A.pmat("plate",.6,.5)
    A.prism(p+"/Foot",(0,0,-.034),.078,.012,blue,72)
    A.prism(p+"/Basin",(0,0,-.028),.083,.012,white,72,r_top=.100)
    A.collider_box(p+"/BaseCol",(0,0,-.031),(.15,.13,.018),pm)
    S.ring_colliders(A,p+"/Rim",(0,0),.095,.100,-.025,-.010,pm,n=48,visual_mat=white)
    S.ring_colliders(A,p+"/Stripe",(0,0),.095,.100,-.010,-.008,pm,n=48,visual_mat=blue)
    for i,x in enumerate((-43,0,43)):
        box(A,p+f"/Seat{i}",(x,0,-11),(16,76,22),white,pm,2)
        for j,s in enumerate((-1,1)):
            box(A,p+f"/End{i}_{j}",(x,s*44,-9),(14,5,30),blue,pm,2)
    for i,s in enumerate((-1,1)):
        box(A,p+f"/Stop{i}",(s*60,0,-8),(6,45,28),white,pm,2)


def add_task(A, spec):
    x,y,z = spec["block"]
    wood = A.mat("Walnut",(.44,.20,.08),.54)
    grip = A.pmat("block",.8,.7)
    A.xform(ROOT+"/Block",(x,y,z))
    cradle(A,ROOT+"/Block",wood,grip)
    shell = A.mat("Slate",(.28,.29,.25),.55)
    chalk = A.mat("Oyster",(.64,.60,.49),.47)
    pearl = A.mat("Nacre",(.90,.83,.69),.23)
    pm = A.pmat("shell",.48,.41)
    edge = A.pmat("polished",.12,.09,combine="min")
    c,l,m = [PARTS[k] for k in ("cup","lid","meat")]
    body(A,"cup",(x,y,z),.315,(0.,0.,.011),(.00015,.00026,.00039))
    box(A,c+"/Sole",(0,0,4),(96,76,8),chalk,pm,3)
    box(A,c+"/Bowl",(0,0,6),(108,53,4),pearl,pm)
    for i,s in enumerate((-1,1)):
        box(A,c+f"/End{i}",(45*s,-6,14),(18,40,20),chalk,pm,3)
        box(A,c+f"/Rim{i}",(44*s,-6,25),(16,40,5.8),pearl,pm)
    box(A,c+"/Rear",(2.5,30,14),(78,16,12),chalk,pm,2)
    box(A,c+"/RearRim",(10,30,23.9),(62,13,7.8),pearl,pm)
    box(A,c+"/Shelf",(0,-27.5,17.4),(86,21,18.8),chalk,pm,1)
    box(A,c+"/Seam",(0,-37,26.8),(76,2,2.2),pearl,edge,.2)
    box(A,c+"/Bill",(-36,34,19),(30,8,2),pearl,pm)
    body(A,"lid",(x,y,z+.028),.079,(0.,0.,.004),(.000044,.000082,.00012))
    box(A,l+"/Valve",(0,0,2.5),(104,54,5),chalk,edge,2)
    box(A,l+"/Front",(0,-31.5,2),(80,13,4),shell,edge,1)
    box(A,l+"/Rear",(0,30,2),(80,10,4),chalk,edge,1)
    box(A,l+"/Shoulder",(-36,25,3),(26,14,6),pearl,edge,1)
    box(A,l+"/Lip",(-36,35,-.4),(7,6,2.8),chalk,pm)
    box(A,l+"/Joint",(50,0,3),(8,35,6),shell,edge)
    valve_rings(A,l)
    body(A,"meat",(x,y+.002,z+.008),.028,(0.,0.,.006),(.000006,.000009,.000012))
    flesh = A.mat("Flesh",(.94,.58,.26),.25)
    box(A,m+"/Body",(0,0,6),(42,27,12),flesh,A.pmat("flesh",.47,.38),4)
    shell_skin(A,m+"/Mantle",A.mat("Mantle",(.66,.36,.18),.3),.365,11.,3.)
    # A paper-thin, compliant mantle skirt lies along the bowl floor.
    # Its two fringes can run into the coarse ends before the solid core does.
    frill = A.mat("Frill",(.43,.115,.046),.4)
    for i,d in enumerate((-1,1)):
        A.box(m+f"/Skirt{i}",(.024*d,0,.00035),(.009,.020,.0006),flesh,.00015)
        for j in range(11):
            A.box(m+f"/Frill{i}_{j}",(.0279*d,(j-5)*.0018,.00055),
                  (.0024,.0015,.001),frill,.0003)
    scar(A,spec,0)
    scar(A,spec,1)
    shell_bin(A,spec)
    serving_plate(A,spec)
    return dict(PARTS)


def scar(A, spec, i):
    k, valve = [("upper","lid"),("lower","cup")][i]
    x,y,z = spec["block"]
    site = spec["foot" if i else "site"]
    q = PARTS[valve]
    u = PARTS[k]
    sy = [-28,-21][i]
    base = [0.,26.8][i]
    d = [-1,1][i]
    white = A.mat("Scar",(.99,.98,.90),.28,emissive=(1.8,1.8,1.65))
    band = A.mat("Band",(.97,.76,.43),.4,emissive=(.68,.40,.14))
    pm = A.pmat("tendon",.12,.08,combine="min")
    body(A,k,(x+site-.0018,y+sy*.001,z+(.028 if not i else .0268)),.006,
         (0.,0.,d*.00042),(.000001,.000001,.000001))
    box(A,u+"/Edge",(0,0,d*.42),(1.4,6,.84),white,pm,.06)
    # On the lower shell an opaque strip covers the insertion. Only the
    # moving front is exposed. The strip has the same length on every cup.
    if i:
        A.box(q+"/Track",(site+.0018,sy*.001,base*.001+.0001),(.009,.006,.0002),band,.00005)
    else:
        A.box(q+"/Track",(site,sy*.001,(base+d*.1)*.001),(.005,.006,.0002),band,.00005)
        A.box(q+"/Finish",(site+.00245,sy*.001,(base+d*.28)*.001),(.00045,.006,.00056),white,.00004)
        # Pale margins of the scar are visible through the gape even in shadow.
        A.box(q+"/ScarLine",(site,(sy-3)*.001,(base+d*.30)*.001),(.005,.00035,.0006),band,.00005)
        for j,t in enumerate((-1,1)):
            A.box(q+f"/Margin{j}",(site+.00215*t,(sy-3.1)*.001,(base+d*.42)*.001),
                  (.0007,.00045,.00084),white,.00005)
    if i:
        # Brittle lamellae interrupt the shelf wherever there is no muscle.
        amber = A.mat("Amber",(.65,.19,.028),.47)
        for j,t in enumerate((-.010,0.,.010)):
            if t != site:
                box(A,q+f"/Flake{j}",(t*1000-1.8,sy,base+.31),(1.4,6,.62),amber,pm,.06)
        return
    # The sides of the recess stop a stroke aimed at the neighbouring scar.
    for j,s in enumerate((-1,1)):
        box(A,q+f"/Fold{j}",(site*1000+s*10.8,sy,base+d*.48),(2,7,.96),
            A.mat("Fold",(.29,.19,.12),.5),pm,.2)
    A.box(PARTS["meat"]+"/Band",(site,-.014,.016),(.005,.005,.008),band,.0005)


def joint(stage, kind, path, a, b, p0, p1, collide=False):
    j = kind.Define(stage,MECH+path)
    j.GetBody0Rel().SetTargets([Sdf.Path(PARTS[a])])
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS[b])])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,p0)))
    j.CreateLocalPos1Attr(Gf.Vec3f(*map(float,p1)))
    j.CreateLocalRot0Attr(Gf.Quatf(1.,0.,0.,0.))
    j.CreateLocalRot1Attr(Gf.Quatf(1.,0.,0.,0.))
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    j.CreateCollisionEnabledAttr(collide)
    j.CreateJointEnabledAttr(True)
    return j


def drive(j, axis, k, damping, target, cap):
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(),axis)
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(k)
    d.CreateDampingAttr(damping)
    d.CreateTargetPositionAttr(target)
    d.CreateMaxForceAttr(cap)


def post_build(H,spec):
    from robodiy_sim import bimanual
    info = dict(bimanual.add_second_arm(H,spec,None))
    st = H["stage"]
    UsdGeom.Scope.Define(st,MECH[:-1])
    h = joint(st,UsdPhysics.RevoluteJoint,"Hinge","cup","lid",(.054,0,.028),(.054,0,0))
    h.CreateAxisAttr("Y")
    h.CreateLowerLimitAttr(0.)
    h.CreateUpperLimitAttr(110.)
    drive(h,"angular",0.,.00022,0.,.025)
    for i,(valve,k) in enumerate((("lid","upper"),("cup","lower"))):
        x = spec["foot" if i else "site"]
        j = joint(st,UsdPhysics.Joint,k+"Link",valve,"meat",(x,-.014,0 if not i else .008),
                  (x,-.016,.020 if not i else 0),True)
        if i:
            for ax in ("transX","transY","rotX","rotY","rotZ"):
                lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(),ax)
                lim.CreateLowAttr(1.)
                lim.CreateHighAttr(-1.)
        drive(j,"transZ", [435.,1350.][i], [3.,8.][i],0.,30.)
        if k in PARTS:
            s = joint(st,UsdPhysics.PrismaticJoint,k+"Shear",valve,k,
                      (x-.0018,[-.028,-.021][i],0 if not i else .0268),(0,0,0))
            s.CreateAxisAttr("X")
            s.CreateLowerLimitAttr(0.)
            s.CreateUpperLimitAttr(spec["lower_length"]+.002 if i else .008)
            drive(s,"linear",1000.,4.,-.006,spec["shear"][i])
    return info


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def frame(env,k):
    s = env.part_state(k)
    return np.array(s["pos"]),_R(s["quat_wxyz"])


def privileged_observation(env):
    sizes = {"cup":[.108,.076,.028], "lid":[.108,.076,.011], "meat":[.042,.027,.014]}
    return {"objects": {k: {"pos":s["pos"],"quat_wxyz":s["quat_wxyz"],"size_m":size}
                        for k,size in sizes.items() for s in [env.part_state(k)]},
            "fixtures": {**{k:env.spec[k] for k in ("block","bin","plate")},
                         "hinge_in_cup":[.054,0,.028],"shoulder_in_lid":[-.036,.025,0],
                         "ledge_z_in_cup":.0268,"scar_lanes_y":[-.028,-.021],
                         "note":"Origins at underside centres. The bill points to -x."}}


def disable(env,k):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+k)).GetJointEnabledAttr().Set(False)
    env.event("release",joint=k)


def on_contact_wants(a,b):
    return (a in PARTS or b in PARTS) and any(k.startswith(("tool:", "robot:")) for k in (a,b))


def on_contact(env,a,b,points,friction=()):
    k, tool = (a,b) if a in PARTS else (b,a)
    if k in ("lid", "cup"):
        step = env.world.current_time_step_index
        if getattr(env, "_lip_step", None) != step:
            env._lip_step = step
            record_lip_impulses(env)
    if k == "lid":
        return
    if not hasattr(env,"_oyster_points"):
        env._oyster_points = {}
    env._oyster_points.setdefault(k,[]).extend((tool,xyz,imp) for xyz,imp in points if any(imp))


def record_lip_impulses(env):
    # The body-level hook merges the lip and shoulder and sorts body names.
    # PhysX retains the actual shape pair and reports the impulse on collider 0.
    if not hasattr(env, "_lip_shapes"):
        env._lip_shapes = {
            PhysicsSchemaTools.sdfPathToInt(PARTS["lid"] + "/LipCol"): ("lid", 1.),
            PhysicsSchemaTools.sdfPathToInt(PARTS["cup"] + "/BillCol"): ("cup", -1.),
        }
        env._lip_impulses = {}
    impulses = env._lip_impulses
    normals = {}
    headers, data = env.sim_if.get_contact_report()
    for h in headers:
        if not h.num_contact_data:
            continue
        if h.collider0 in env._lip_shapes:
            lip, other, sign = h.collider0, h.collider1, 1.
        elif h.collider1 in env._lip_shapes:
            lip, other, sign = h.collider1, h.collider0, -1.
        else:
            continue
        tool = env.name_of(str(PhysicsSchemaTools.intToSdfPath(other)))
        if not tool.startswith(("tool:", "robot:")):
            continue
        shell, opening = env._lip_shapes[lip]
        if shell not in normals:
            normals[shell] = opening * frame(env, shell)[1][:, 2]
        total = sum(np.dot(data[i].impulse, normals[shell])
                    for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data))
        key = (shell, tool)
        impulses[key] = impulses.get(key, 0.) + sign * total


def cut(env,st,k,p,R,y0,z0,pts):
    # The moving front is entirely inside the first millimetre of the
    # lining. Measure travel on its guide, not the noisy contact centroid.
    x = env.spec["foot" if k=="lower" else "site"]
    stroke = (R.T@(frame(env,k)[0]-p))[0] - x + .0018
    length = env.spec["lower_length"] if k=="lower" else .005
    if st[k] < length:
        prev = st.get(k+"Prev",0.)
        shear = 0.
        for t,xyz,imp in pts:
            a,b,c = R.T@(xyz-p)
            if abs(c-z0)<=.001 and abs(b-y0)<=.0035:
                shear += abs(np.dot(imp,R[:,0]))
        # Advancing under contact works against the preloaded 2-4 N drive.
        # A jump in free flight cannot fill a gap in the swept interval.
        if shear>1e-6 and stroke>prev and prev<=st[k]+.00015:
            st[k] = max(st[k],min(stroke,length))
        st[k+"Prev"] = stroke
        if st[k] >= length:
            disable(env,k+"Link")
            # Leave the severed front parked beyond the scar, with no return load.
            d = UsdPhysics.DriveAPI.Get(env.stage.GetPrimAtPath(MECH+k+"Shear"),"linear")
            d.GetTargetPositionAttr().Set(length+.001)
            if k=="lower":
                # The severed front recoils into a shallow nacre pocket.
                # Pushing on past its unloaded position bends the pocket wall.
                d.GetStiffnessAttr().Set(3000.)
                d.GetMaxForceAttr().Set(20.)
    return stroke*1000


def flake_load(pts,p,R,foot):
    # Resolve each projecting lamella separately from the broad shelf.
    pairs = {}
    for tool,xyz,imp in pts:
        x,y,z = R.T@(xyz-p)
        if abs(y+.021)>.0032 or not .02685<z<.02765:
            continue
        for t in (-.010,0.,.010):
            if t != foot and abs(x-t+.0018)<.00090:
                # Distinguish opposing jaw patches even when the recorder
                # assigns both fingers the same tool name.
                axis = int(np.argmax(abs(R.T@imp)))
                side = (x-t+.0018,y+.021,z-.02711)[axis] > 0
                key = (t,tool,axis,side)
                pairs[key] = pairs.get(key,np.zeros(3))+imp
    return [30*sum(np.linalg.norm(v) for key,v in pairs.items() if key[0]==t)
            for t in (-.010,0.,.010) if t != foot]


def side_load(pts,p,R):
    # Opposing jaws on the long walls can cancel at the wrist. Integrate
    # the transverse normal load separately on each wall and tool.
    pairs = {}
    for tool,xyz,imp in pts:
        y = np.dot(xyz-p,R[:,1])
        if abs(y) >= .0368:
            key = (tool,y>0)
            pairs[key] = pairs.get(key,0.) + np.dot(imp,R[:,1])
    return 30*sum(abs(v) for v in pairs.values())


def pocket_load(pts,p,R):
    # Only the bill-facing side of the front transmits a forward push.
    pairs = {}
    for tool,xyz,imp in pts:
        if np.dot(xyz-p,R[:,0]) < 0:
            pairs[tool] = pairs.get(tool,0.) + np.dot(imp,R[:,0])
    return 30*sum(abs(v) for v in pairs.values())


def extra_state(env):
    if not hasattr(env,"_oyster"):
        env._oyster = {"upper":0.,"lower":0.,"peeled":False}
    st = env._oyster
    pts = getattr(env,"_oyster_points",{})
    env._oyster_points = {}
    p,R = frame(env,"cup")
    q,U = frame(env,"lid")
    m,M = frame(env,"meat")
    x = env.spec["site"]
    angle = math.degrees(math.atan2(-(R.T@U)[2,0],(R.T@U)[0,0]))
    local = R.T@(m-p)
    ext = (q + U@[x,-.014,0] - m - M@[x,-.016,.020])@U[:,2]
    tension = max(0.,ext*435) if st["upper"] < .005 else 0.
    upper = cut(env,st,"upper",q,U,-.028,0.,pts.get("upper",[]))
    if not st["peeled"] and angle>100:
        disable(env,"Hinge")
        st["peeled"] = True
    base_free = st["lower"] >= env.spec["lower_length"]
    lower = cut(env,st,"lower",p,R,-.021,.0268,pts.get("lower",[]))
    lip_impulses = getattr(env, "_lip_impulses", {})
    loads = [30 * sum(max(0., j) for (part, _), j in lip_impulses.items() if part == shell)
             for shell in ("lid", "cup")]
    lip_impulses.clear()
    # Separate opposing contact patches so a squeeze cannot cancel itself.
    patches, spans = {}, {}
    for tool,xyz,imp in pts.get("meat",[]):
        r = M.T@(xyz-m)-[0,0,.006]
        f = M.T@imp
        axis = int(np.argmax(abs(f)))
        face = (tool,axis,1 if r[axis]>0 else -1)
        spans.setdefault(face,[]).append(r)
        patches[face] = patches.get(face,0.)+f[axis]
    inward = 30*sum(abs(v) for v in patches.values())
    broad = max((np.linalg.norm(np.ptp(v,axis=0)) for v in spans.values()),default=0.)
    flakes = flake_load(pts.get("cup",[]),p,R,env.spec["foot"])
    pocket = 0.
    if base_free and lower > env.spec["lower_length"]*1000+1.:
        pocket = pocket_load(pts.get("lower",[]),frame(env,"lower")[0],R)
    return {"pocket_N":pocket, "cup_side_N":side_load(pts.get("cup",[]),p,R), "flakes":flakes,"face_span_mm":float(broad*1000),"angle":angle,"peeled":st["peeled"],"rise_mm":(local[2]-.008)*1000,
            "tension":tension,"upper_lip":loads[0],"lower_lip":loads[1],"inward":inward,
            "shear_mm":upper,"lower_mm":lower,"cut_top":st["upper"]*1000,"cut_base":st["lower"]*1000,
            "meat_local":local.tolist(),"gape_mm":108*math.sin(math.radians(angle))}

"""A rigid skin-on training portion with three independently sprung extraction sites."""
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "debone-the-salmon-fillet"
TITLE = "Debone a salmon fillet"
GOAL = "Remove all three pin bones intact into the bowl and serve the unmarked salmon skin down on the platter."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT, DECK, H = 0.80, 0.824, 0.030
COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1 = -.34, 1.08, -.78, .78
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = FAST_CONTACTS = FRICTION_ANCHORS = IK_SMOOTH = True
MAIN_CAM = ((1.025, -.52, 1.48), (.39, -.03, .87), 22.)
PIP_OFF, PIP_FOCAL = (.039, -.126, .094), 42.
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
MECH = ROOT + "/Mech/"
DECLARED_JOINTS = [MECH+f"{guide}{i}" for i in range(3) for guide in ("Lift","Draw","Root")]
PARTS = {k: ROOT + "/" + k for k in ["fillet", "ring0", "ring1", "ring2", "bone0", "bone1", "bone2"]}
SEALABLE = dict.fromkeys(PARTS, False)
SIZE = [.076, .126, H]
BOWL_R, BOWL_H = .058, .042
PLATE = [.120, .168]
# Warning lamps respond to measured loads, including the parked arm.
WARN_CROSS, WARN_LIFT, WARN_DOWN = 2., 1.2, 7.
KNEE = .002  # length of the silver neck
SQUEEZE_LIMIT, WARN_SQUEEZE = 12., 5.
LIMITS = (("snap", 3.6), ("tear", 2.4), ("bruise", 13.))
READING_MARGIN = .05  # N or mm, also applied by the verifier


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    pos = lambda x, y: [round(x + rng.uniform(-.01,.01), 5), round(y + rng.uniform(-.01,.01), 5)]
    board = pos(.395, .0)
    sites = []
    for i in range(3):
        tilt, rake = np.radians([rng.uniform(28,48), rng.uniform(-25,25)])
        u = [math.sin(tilt)*math.sin(rake), -math.sin(tilt)*math.cos(rake), math.cos(tilt)]
        sites.append(dict(axis=u, y=(i-1)*.036, tip=rng.uniform(.003,.005),
                          stroke=.002+rng.uniform(.012,.017), drag=rng.uniform(5.,7.)))
    platter, bowl = pos(.55, .0), pos(.39,-.22)
    for site in sites:
        u = np.asarray(site["axis"])
        neck_deg = math.degrees(math.acos(u[2]))
        sense = rng.choice([-1, 1])
        # Keep the deeper leg at least 25 degrees above the plane of the skin.
        upper = min(25.,65.-neck_deg) if sense>0 else 25.
        bend_deg = rng.uniform(min(19.,upper-2.),upper)
        tilt = math.radians(neck_deg+sense*bend_deg)
        v = u.copy()
        v[:2] *= math.sin(tilt)/np.linalg.norm(u[:2])
        v[2] = math.cos(tilt)
        site["root_axis"] = v.tolist()
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0., -.32, BT+.012],
        "clear_top_z": .92, "board": board, "sites": sites, "platter": platter, "bowl": bowl,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["sites[].axis", "sites[].stroke", "sites[].drag", "sites[].root_axis"]}


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_counter(A, spec)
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
    """Laminate worktop on sage cabinets with two riser plates."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, y in enumerate((-.32, .32)):
        A.box(ROOT + f"/Bench/Riser{i}", (0.0, y, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"counter_top_z": BT}


def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True, phase=0.):
    """Visual tube (or bore wall) mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n + phase
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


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


def block(A, path, center, size, look, pm):
    A.box(path, center, size, look, .0015)
    A.collider_box(path+"Col", center, size, pm, .0003)


def meters(A):
    """Two centre-zero pointers. Only their graphics change in response to the measured load."""
    frame = A.mat("GaugeCase",(.028,.052,.069),.31,.27)
    face = A.mat("Dial",(.93,.88,.73),.52)
    warn = A.mat("Amber",(.94,.24,.015),.40)
    lamp = A.mat("LoadLamp",(1.,.32,.01),.3,0,emissive=(1.,.24,.0))
    for i,color in enumerate(((.0,.39,.54),(.78,.05,.08))):
        p = ROOT+f"/Meter{i}"
        A.xform(p,(.265,(i-.5)*.069,BT))
        A.prism(p+"/Case",(0,0,.010),.032,.020,frame,48)
        A.prism(p+"/Face",(0,0,.020),.030,.001,face,48)
        A.collider_box(p+"/Base",(0,0,.010),(.061,.061,.020),A.pmat("case",.45,.4))
        for k in range(-8,9):
            tick = p+f"/Mark{k+8}"
            A.xform(tick,(0,0,.0207),-k*14.)
            A.box(tick+"/Ink",(0,.025,0),(.001 if k else .002,.003 if k%2 else .006,.00025),
                  frame if abs(k)<4 else warn,.00005)
        # One lamp for total transverse load, two for pressure on opposite banks.
        for j,x in enumerate((-.011,.011) if i==0 else (0.,)):
            path = p+f"/Lamp{j}"
            A.prism(path+"Well",(x,-.013,.021),.004,.0004,frame,24)
            A.prism(path,(x,-.013,.0213),.0033,.0004,lamp,24)
            UsdGeom.Imageable(A.stage.GetPrimAtPath(path)).MakeInvisible()
        if i == 0:
            path = p+"/FlankLamp"
            A.prism(path+"Well",(0,-.013,.021),.0039,.0004,frame,24)
            A.prism(path,(0,-.013,.0213),.0032,.0004,lamp,24)
            UsdGeom.Imageable(A.stage.GetPrimAtPath(path)).MakeInvisible()
        needle = A.mat(f"Needle{i}",color,.37)
        A.xform(p+"/Pointer",(0,0,.0214),.001)
        A.box(p+"/Pointer/Hand",(0,.010,0),(.0016,.028,.0006),needle,.00018)
        A.prism(p+"/Pivot",(0,0,.022),.003,.002,frame)
        for j in range(i+1):
            A.prism(p+f"/Key{j}",(j*.006-.003*i,-.018,.021),.002,.0005,needle)


def display(env,st,med,R):
    active = int(np.argmax(med[:,2]))
    site = env.spec["sites"][active]
    u = R@site["root_axis" if st["phase"][active] else "axis"]
    east = np.array([1.,0.,0.])-u[0]*u
    east /= np.linalg.norm(east)
    # Use the vector from the reading with the median magnitude. Separate
    # component medians can cancel even while the total stays high.
    readings = [row[active] for row in st["history"]]
    vector = sorted(readings,key=lambda r:r[2])[1][5:8]
    for i,axis in enumerate((east,np.cross(u,east))):
        angle = round(float(np.clip(-28.*(axis@vector),-112.,112.)),1)
        if angle != st["dial"][i]:
            prim = env.stage.GetPrimAtPath(ROOT+f"/Meter{i}/Pointer")
            UsdGeom.XformCommonAPI(prim).SetRotate(Gf.Vec3f(0,0,angle))
            st["dial"][i] = angle
    flags = (med[:,3].max()>=WARN_DOWN, med[:,4].max()>=WARN_DOWN, med[active,2]>=WARN_CROSS)
    for j,flag in enumerate(flags):
        if flag != st["lamps"][j]:
            prim = env.stage.GetPrimAtPath(ROOT+f"/Meter{j//2}/Lamp{j%2}")
            UsdGeom.Imageable(prim).GetVisibilityAttr().Set("inherited" if flag else "invisible")
            st["lamps"][j] = bool(flag)
    for i,lift in enumerate(med[:,1]):
        flag = bool(lift>=WARN_LIFT)
        if flag != st["warn"][i]:
            prim = env.stage.GetPrimAtPath(PARTS[f"ring{i}"]+"/Warning")
            UsdGeom.Imageable(prim).GetVisibilityAttr().Set("inherited" if flag else "invisible")
            st["warn"][i] = flag


def fixtures(A, spec):
    meters(A)
    teal = A.mat("Teal", (.045,.30,.29), .62)
    china = A.mat("Porcelain", (.89,.95,.97), .23)
    blue = A.mat("Cobalt", (.018,.085,.23), .27)
    hard = A.pmat("china", .55, .42)
    grip = A.pmat("grip", 1.25, 1.1, "max")
    for key, w, l, mat, pm in (("board", .13, .18, teal, grip), ("platter", .132, .18, china, hard)):
        p = ROOT+"/"+key
        A.xform(p, (*spec[key], DECK))
        block(A,p+"/Base",(0,0,-.019),(w,l,.010),mat,pm)
        for j,(x,dx) in enumerate(((0,.014), (w/4+.0125,w/2-.025),(-w/4-.0125,w/2-.025))):
            block(A,p+f"/Rail{j}",(x,-.015 if j==0 else 0,-.007),(dx,l-.030 if j==0 else l,.014),mat,pm)
        if key == "board":
            block(A,p+"/HeadStop",(0,-.0665,.003),(.080,.006,.006),teal,pm)
        else:
            for j,s in enumerate((-1,1)):
                block(A,p+f"/Edge{j}",(.063*s,0,.004),(.006,l,.008),blue,pm)
                if s<0:
                    block(A,p+"/Front",(0,-.087,.004),(.120,.006,.008),blue,pm)
                block(A,p+f"/Tail{j}",(.043*s,.087,.004),(.034,.006,.008),blue,pm)
    p = ROOT+"/bowl"
    A.xform(p, (*spec["bowl"], BT))
    A.prism(p+"/Base", (0,0,.002), BOWL_R+.005,.004,blue,48)
    A.collider_box(p+"/Floor", (0,0,.002), (.126,.126,.004),hard,.00025)
    # The wall and its glaze share the 32 tangent planes of the physical rim.
    half = math.pi/32
    inner = BOWL_R/math.cos(half)
    _tube(A,p+"/Side",BOWL_R+.005,inner,.004,BOWL_H-.001,blue,32,phase=half)
    _tube(A,p+"/Rim",BOWL_R+.005,inner,BOWL_H-.001,BOWL_H,china,32,phase=half)
    S.ring_colliders(A,p+"/Wall",(0.,0.),BOWL_R,BOWL_R+.005,.004,BOWL_H,hard,n=32)


def add_task(A, spec):
    fixtures(A,spec)
    salmon = A.mat("Salmon", (.93,.21,.092),.42)
    cream = A.mat("Fat", (1.,.69,.48),.47)
    coral = A.mat("Coral", (.78,.125,.055),.43)
    dark = A.mat("Ring", (.27,.036,.022),.46)
    skin = A.mat("Skin", (.075,.135,.155),.26,.42)
    flesh = A.pmat("flesh",.55,.43)
    wet = A.pmat("pin",.55,.55,"min")
    white = A.mat("Bone", (.995,.966,.80),.27)
    silver = A.mat("Silver", (.74,.84,.99),.21,.66)
    yellow = A.mat("Warning",(1.,.74,.01),.45,0,emissive=(.65,.43,.0))
    x,y = spec["board"]
    p = PARTS["fillet"]
    fp = S.rigid(A,p,(x,y,DECK),0.,.348)
    mass = UsdPhysics.MassAPI(fp)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0,0,.014))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(.00051,.00020,.00063))
    block(A,p+"/Skin",(0,0,.002),(.076,.126,.004),skin,flesh)
    block(A,p+"/Loin",(0,0,.007),(.076,.126,.006),salmon,flesh)
    for j,s in enumerate((-1,1)):
        block(A,p+f"/Side{j}",(.031*s,0,.021),(.014,.126,.022),salmon,flesh)
        block(A,p+f"/End{j}",(0,.058*s,.020),(.048,.010,.020),salmon,flesh)
        for k in range(10):
            a = -.060+.012*k
            A.curve(p+f"/Flake{j}_{k}",[(s*.024,a,.0321),(s*.033,a+.003,.0321),(s*.037,a+.008,.0316)],.0012,cream)
    for j,s in enumerate((-1,1)):
        block(A,p+f"/Join{j}",(0,s*.018,.020),(.048,.004,.020),coral,flesh)
    for i,site in enumerate(spec["sites"]):
        z = DECK+H
        r,b = PARTS[f"ring{i}"], PARTS[f"bone{i}"]
        origin = (x,y+site["y"],z)
        rp = S.rigid(A,r,origin,0.,.028)
        UsdPhysics.MassAPI(rp).CreateDiagonalInertiaAttr(Gf.Vec3f(6e-6,8e-6,1e-5))
        UsdPhysics.MassAPI(rp).CreateCenterOfMassAttr(Gf.Vec3f(0,0,-.006))
        # Raised shoulders flank a narrow valley. The central cut follows the buried pin.
        for j,s in enumerate((-1,1)):
            block(A,r+f"/Land{j}",(s*.0156,0,-.004),(.0148,.031,.019),salmon,flesh)
            for k in range(3):
                a = -.011+.010*k
                A.curve(r+f"/Fat{j}_{k}",[(s*.0105,a,.00555),(s*.018,a+.001,.00555),(s*.0225,a+.003,.00555)],.00085,cream)
        A.box(r+"/Core",(0,0,-.007),(.0164,.031,.014),coral,.0006)
        for j,s in enumerate((-1,1)):
            A.collider_box(r+f"/Lip{j}",(s*.0065,0,-.001),(.007,.030,.002),flesh,.0002)
        _tube(A,r+"/Eye",.0058,.0021,0,.00022,dark,32)
        A.prism(r+"/Slit",(0,0,.00004),.00205,.00008,dark,24)
        _tube(A,r+"/Warning",.0075,.0058,.0001,.00032,yellow,32)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(r+"/Warning")).MakeInvisible()
        bp = S.rigid(A,b,origin,0.,.012)
        ma = UsdPhysics.MassAPI(bp)
        ma.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6,1e-6,5e-7))
        u = np.array(site["axis"])
        v = np.array(site["root_axis"])
        root = -KNEE*u-(site["stroke"]-KNEE)*v
        ma.CreateCenterOfMassAttr(Gf.Vec3f(*map(float,.38*root)))
        tip = site["tip"]
        A.box(b+"/Tip",(0,0,tip/2),(.0036,.0032,tip),white,.00048)
        A.collider_box(b+"/Grip",(0,0,tip/2),(.0036,.0032,tip),wet,.00015)
        # A short round neck turns into a slender tapered shaft.
        def section(d, rad):
            offset = -u*min(d,KNEE)-v*max(0.,d-KNEE)
            return [(offset + rad*np.array([math.cos(a), math.sin(a),0])).tolist()
                    for a in np.arange(12)*math.pi/6]
        for j,(d0,d1,look) in enumerate(((0,.002,silver),(.002,site["stroke"]-.002,white),
                                          (site["stroke"]-.002,site["stroke"],dark))):
            A.hull(b+f"/Stem{j}",section(d0,.00135-d0*.025)+section(d1,.00135-d1*.025),look)
        for j,(d0,d1) in enumerate(((0.,KNEE),(KNEE,site["stroke"]))):
            col = A.hull(b+f"/Shaft{j}",section(d0,.00135-d0*.025)+section(d1,.00135-d1*.025),None)
            A.make_collider(col,wet,.00015)
            UsdGeom.Imageable(col).MakeInvisible()
    return {"portion":p}


def slide(stage,name,parent,body,offset,u,low,high,k,damp,enabled=True,rest=0.):
    j = UsdPhysics.PrismaticJoint.Define(stage,MECH+name)
    j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[parent])])
    j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[body])])
    j.CreateAxisAttr("Z")
    j.CreateCollisionEnabledAttr(False)
    q = Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*map(float,u))).GetQuat()
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,offset)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    j.CreateLocalRot0Attr(Gf.Quatf(q))
    j.CreateLocalRot1Attr(Gf.Quatf(q))
    j.CreateLowerLimitAttr(low)
    j.CreateUpperLimitAttr(high)
    j.CreateJointEnabledAttr(enabled)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(k)
    d.CreateDampingAttr(damp)
    d.CreateTargetPositionAttr(rest)
    d.CreateTargetVelocityAttr(0.)
    d.CreateMaxForceAttr(100.)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())


def post_build(HH,spec):
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(HH,spec,None))
    st = HH["stage"]
    UsdGeom.Scope.Define(st,ROOT+"/Mech")
    for i,a in enumerate(spec["sites"]):
        slide(st,f"Lift{i}","fillet",f"ring{i}",(0,a["y"],H),(0,0,1),0.,.009,1200.,12.)
        slide(st,f"Draw{i}",f"ring{i}",f"bone{i}",(0,0,0),a["axis"],0.,.032,900.,6.)
        slide(st,f"Root{i}",f"ring{i}",f"bone{i}",KNEE*np.array(a["axis"]),a["root_axis"],
              -.002,.032,900.,6.,enabled=False,rest=-KNEE)
    return info


def CAMERAS(spec):
    return {"overview": MAIN_CAM,
            "dials": ((.265,0,1.04),(.265,.0001,.82),22.),
            "plan": ((.426,-.055,1.47),(.426,-.055,.826),29.),
            "across": ((.585,0,.993),(.395,0,.854),37.),
            "along": ((.395,-.195,.944),(.395,0,.854),41.),
            "roots": ((.395,-.005,1.094),(.395,0,.854),39.)}


def name_of(p):
    if "/Meter" in p: return "dial"
    for name in ("board","platter","bowl","Bench"):
        if "/"+name+"/" in p: return name.lower()
    return None


def privileged_observation(env):
    sp = env.spec
    ob = {}
    for k in PARTS:
        st = env.part_state(k)
        ob[k] = {f:np.round(st[f],6).tolist() for f in ("pos","quat_wxyz")}
    for i,s in enumerate(sp["sites"]):
        ob[f"bone{i}"].update(tip_m=s["tip"], width_m=.0036, note="Origin at the foot of the upright white end")
    ob["fillet"].update(size=SIZE, note="Origin at skin centre, rings measured at their eyes")
    return {"objects":ob,"fixtures":{**{k:sp[k] for k in ("board","bowl","platter")},
            "pointer_deg_clockwise":[-x for x in state(env)["dial"]],
            "deck_z":DECK,"ring_shoulder_m":.0055,"channel_x_m":[.007,.025],"channel_depth_m":.014,
            "platter_inside":PLATE,"bowl_inside_radius":BOWL_R,"bowl_rim_z":BT+BOWL_H}}


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def report_loads(env, st):
    """Add the shaft sensor to the existing hand guard for this episode."""
    class ShaftStop(Exception):
        pass

    move, guard = env.move_tcp, env._guard

    def shaft_guard(limit):
        held, check = guard(limit)
        def read():
            # React to the first load reading. Waiting for the injury filter
            # or backing off along the tool axis can pull the shaft harder.
            if st["history"]:
                for i, row in enumerate(st["history"][-1]):
                    if st["phase"][i] < 2 and row[2] >= WARN_CROSS:
                        raise ShaftStop(i, row[2])
            return check()
        return held, read

    def with_warnings(*args, **kwargs):
        st["alerts"].clear()
        try:
            reply = move(*args, **kwargs)
        except ShaftStop as stop:
            i, load = stop.args
            st["alerts"].add(f"site {i+1}: cross load")
            # Give way at the measured joints, retaining the jaw command.
            env.cmd_vel[:] = 0.
            env.cmd[:7] = env.robot.get_joint_positions()[:7]
            env.hold(.25)
            env.sync_yaw()
            rest = round(float(np.linalg.norm(args[0]-env.tcp()))*1000, 2)
            env.event("guarded_stop", stopped_by="shaft", site=i, force_N=load, remaining_mm=rest)
            reply = dict(reached=False, stopped_on_contact=True, stopped_by="shaft",
                         contact_force_N=load, remaining_mm=rest)
        return readings(reply)
    def readings(reply):
        reply["flank_pressure_N"] = st["squeeze"]
        if st["alerts"]:
            reply["load_warnings"] = sorted(st["alerts"])
        if st["injury"]:
            reply["damage"] = sorted(f"site {i+1}: {kind}" if i>=0 else kind for kind,i in st["injury"])
        return reply
    jaw = env.set_jaw
    def jaw_readings(*args, **kwargs):
        st["alerts"].clear()
        return readings(jaw(*args, **kwargs))
    env.set_jaw = jaw_readings
    env._guard = shaft_guard
    env.move_tcp = with_warnings


def state(env):
    if not hasattr(env,"salmon"):
        env.salmon = dict(phase=[0]*3, anchor=[0.]*3, changes=[], step=-1, centres=[env.spec["board"]]*3, across=(1.,0.), forces=np.zeros((3,8)), history=[],
                          squeeze=0., squeeze_history=[], squeeze_lamp=False,
                          fish_centre=np.zeros(3), fish_x=np.array([1.,0.,0.]), side_push=np.zeros(2),
                          loaded=[False]*3, injury=set(), peaks=np.zeros(3), dial=[0.,0.], warn=[False]*3,
                          lamps=[False]*3, alerts=set())
        report_loads(env, env.salmon)
    return env.salmon


def on_contact_wants(n0,n1):
    return n0.startswith(("bone","ring","fillet")) and n1.startswith(("tool:","robot:"))


def on_contact(env,n0,n1,points,friction=()):
    # Hook names are sorted. Recover the original collider order to give both
    # impulse terms their sign, including across two opposed finger contacts.
    st = state(env)
    tick = env.world.current_time_step_index
    if st["step"] == tick: return
    st["step"] = tick
    headers, pts, anchors = env.sim_if.get_full_contact_report()
    for h in headers:
        if not h.num_contact_data: continue
        a,b = env._cname.get(h.collider0),env._cname.get(h.collider1)
        if a is None or b is None:
            from pxr import PhysicsSchemaTools
            a,b = (env.name_of(str(PhysicsSchemaTools.intToSdfPath(c))) for c in (h.collider0,h.collider1))
        if not on_contact_wants(*sorted((a,b))): continue
        k,sg = (a,30.) if a<b else (b,-30.)
        if k == "fillet":
            # Integrate normal impulses on the two outer flanks separately. A
            # loaded flank counts even when its opposing jaw is clear.
            for j in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
                c = pts[j]
                x = (np.array(c.position)-st["fish_centre"]) @ st["fish_x"]
                if abs(x) >= .036:
                    side = int(x > 0)
                    st["side_push"][side] += (1-2*side)*sg*(np.array(c.impulse)@st["fish_x"])
            continue
        i = int(k[-1])
        v = st["forces"][i]
        for data,start,count,off in ((pts,h.contact_data_offset,h.num_contact_data,0),
                                     (anchors,h.friction_anchors_offset,h.num_friction_anchors_data,3)):
            for j in range(start,start+count):
                c = data[j]
                if k.startswith("bone"):
                    for d in range(3): v[off+d] += sg*c.impulse[d]
                else:
                    side = int((c.position[0]-st["centres"][i][0])*st["across"][0] +
                               (c.position[1]-st["centres"][i][1])*st["across"][1] >= 0)
                    v[6+side] -= sg*c.impulse[2]


def set_root_guide(env, st, i, engaged):
    """Change guides at the elbow, including an early elastic withdrawal."""
    neck, root = MECH+f"Draw{i}", MECH+f"Root{i}"
    old, new = (neck,root) if engaged else (root,neck)
    for joint,enabled in ((old,False),(new,True)):
        UsdPhysics.Joint(env.stage.GetPrimAtPath(joint)).GetJointEnabledAttr().Set(enabled)
        st["changes"].append(dict(joint=joint,change="engaged" if enabled else "clear",
                                  t=env.world.current_time))
    st["phase"][i] = int(engaged)
    env.event("silver" if engaged else "reseated",site=i,
              label="Silver neck clear" if engaged else "Neck back in its eye")


def extra_state(env):
    """At 30 Hz each root records guide travel and patch lift (mm), transverse
    magnitude, left/right downward loads, transverse vector, normal vector
    and friction vector (N). Only loaded travel before guide release counts.
    """
    st = state(env)
    fish = env.part_state("fillet")
    R = _rotm(fish["quat_wxyz"])
    xyz = np.array(fish["pos"])
    st["fish_centre"], st["fish_x"] = xyz, R[:,0]
    left, right = np.maximum(0.,st["side_push"])
    squeeze = round(float(left+right),4)
    st["side_push"].fill(0.)
    st["squeeze_history"] = (st["squeeze_history"]+[squeeze])[-3:]
    if len(st["squeeze_history"]) == 3:
        st["squeeze"] = float(np.median(st["squeeze_history"]))
        lit = st["squeeze"] >= WARN_SQUEEZE
        if lit != st["squeeze_lamp"]:
            lamp = env.stage.GetPrimAtPath(ROOT+"/Meter0/FlankLamp")
            UsdGeom.Imageable(lamp).GetVisibilityAttr().Set("inherited" if lit else "invisible")
            st["squeeze_lamp"] = lit
        if lit:
            st["alerts"].add("fillet: flank pressure")
        if st["squeeze"] > round(SQUEEZE_LIMIT+READING_MARGIN,4) and ("flank bruise",-1) not in st["injury"]:
            st["injury"].add(("flank bruise",-1))
            env.event("flank_bruise",load=st["squeeze"],label="Flank pressure bruised the flesh")
    rows = []
    st["centres"] = []
    st["across"] = R[:,0]
    for i,a in enumerate(env.spec["sites"]):
        ring = np.array(env.part_state(f"ring{i}")["pos"])
        st["centres"].append(ring)
        bone = np.array(env.part_state(f"bone{i}")["pos"])
        turned = st["phase"][i] != 0
        u = R@a["root_axis" if turned else "axis"]
        neck = R@a["axis"]*KNEE
        lift = float((ring-xyz)@R[:,2])-H
        out = (KNEE+float((bone-ring-neck)@u)) if turned else float((bone-ring)@u)
        if st["phase"][i]==2:
            out = a["stroke"]
        v = st["forces"][i]
        f = v[:3]+v[3:6]
        side = f-(f@u)*u if st["phase"][i]<2 else np.zeros(3)
        rows.append([out*1000,lift*1000,np.linalg.norm(side),*v[6:],*side,*v[:6]])
    st["forces"].fill(0)
    # Score exactly the same precision and complete windows as the record.
    rows = np.round(rows,4).tolist()
    st["history"].append(rows)
    st["history"] = st["history"][-3:]
    med = np.median(st["history"],axis=0) if len(st["history"])==3 else []
    if len(med):
        display(env,st,med,R)
    for i,(m,a) in enumerate(zip(med,env.spec["sites"])):
        path = MECH+f"Root{i}"
        if st["phase"][i]==0 and m[0]>=1000*KNEE:
            # The second guide passes through the elbow. Both frames have the
            # same unloaded body orientation and the spring preload matches.
            set_root_guide(env,st,i,True)
        elif st["phase"][i]==1 and not st["loaded"][i] and m[0]<1.85:
            # The neck re-enters the eye on recoil. Allow 0.15 mm of play so
            # settling at the shoulder cannot chatter between the two guides.
            set_root_guide(env,st,i,False)
        extension = m[0]*.001-KNEE
        if st["phase"][i]==1 and not st["loaded"][i] and extension>=.002:
            d = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path),"linear")
            st["anchor"][i] = extension-900.*(KNEE+extension)/6200.
            d.GetTargetPositionAttr().Set(st["anchor"][i])
            d.GetStiffnessAttr().Set(6200.)
            d.GetDampingAttr().Set(40.)
            d.GetMaxForceAttr().Set(float(a["drag"]))
            st["loaded"][i] = True
            st["changes"].append(dict(joint=path,change="sliding drag",t=env.world.current_time))
        if st["phase"][i]==1 and st["loaded"][i] and extension-st["anchor"][i]>.0016:
            st["anchor"][i] = extension-.00145
            d = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path),"linear")
            d.GetTargetPositionAttr().Set(st["anchor"][i])
        if st["phase"][i]==1 and m[0]>=1000*a["stroke"]:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(False)
            st["phase"][i]=2
            env.event("released",site=i,label="Root band clear")
            st["changes"].append(dict(joint=path,change="guide released",t=env.world.current_time))
        for value,warning,name in ((m[2],WARN_CROSS,"cross load"),(m[1],WARN_LIFT,"lift"),
                                   (m[3],WARN_DOWN,"pressure -x"),(m[4],WARN_DOWN,"pressure +x")):
            if value>=warning:
                st["alerts"].add(f"site {i+1}: {name}")
        for j,((injury,limit),value) in enumerate(zip(LIMITS,(m[2],m[1],max(m[3:5])))):
            st["peaks"][j] = max(value,st["peaks"][j])
            if value>round(limit+READING_MARGIN, 4) and (injury,i) not in st["injury"]:
                st["injury"].add((injury,i))
                env.event(injury,site=i,load=float(value),label=f"Site {i+1}: {injury}")
    other = "left" if env.arm=="right" else "right"
    return {"flank_N":squeeze,"roots":rows,"phase_pin":list(st["phase"]),"other_attached":env.arms[other]["attached"],
            "damage":sorted(st["injury"]),"worst":st["peaks"].round(4).tolist()}


def audit_extra(env):
    return {"declared_joint_changes":state(env)["changes"],
            "note":"After take-up each yielding spring advances its rest position with the slip until release."}

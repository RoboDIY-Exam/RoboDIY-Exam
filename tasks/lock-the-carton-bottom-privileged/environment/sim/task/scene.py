"""An open-bottom packing frame and four scored flaps with independent tongue shoulders."""
import math
import numpy as np
from pxr import Gf, PhysicsSchemaTools, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "lock-the-carton-bottom"
TITLE = "Lock the bottom of a carton"
GOAL = "Close and test the carton bottom, then pack the blue box."
LEVEL = "hard"
INTRO_LINE = "Two arms and two prints. Find the springier dust score and prove each shoulder."
FOOTER = "Scored folds and elastic slot ends are declared. Printing is a charged tool-station service."
ROOT = S.ROOT
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = FAST_CONTACTS = IK_SMOOTH = True
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
BT = .80
MAIN_CAM = ((1.67, -.71, 1.72), (.23, 0., 1.02), 20.)
PIP_OFF = (.20, -.14, -.11)
PIP_FOCAL = 40.
FLAPS = ("receiver", "dust_n", "dust_p", "final")
SIDES = (("n", -1), ("p", 1))
PARTS = {k: ROOT + "/Board/" + k for k in FLAPS}
for side, sign in SIDES:
    for k in ("lip_", "wing_"):
        PARTS[k + side] = ROOT + "/Board/" + k + side
PARTS["product"] = ROOT + "/Product"
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Scores/"]
X, Y, WALL_H = .056, .042, .079
GAUGE = .0012
# All score coordinates are measured with the bottom folded flat.
PIVOTS = {"receiver": (-X, 0., .0015), "dust_n": (0., -Y, -.0003),
          "dust_p": (0., Y, -.0003), "final": (X, 0., -.0020)}
AXES = {"receiver": "Y", "final": "Y", "dust_n": "X", "dust_p": "X"}
SIGNS = {"receiver": 1, "final": -1, "dust_n": -1, "dust_p": 1}
LIP_X, LIP_Y, WING_X, WING_Y = -.016, .020, -.016, .007
WING_R = .017
DOT_Y = .016
FLAT_DEG = 5.2
MARK_Z = .00066
CLOSED_LEVEL = .0036
# Inspection allowances include the contact skin and the resolution of a depth image.
GAUGE_LIMITS = {"overlap_min_mm": 1.85, "height_min_mm": -.10, "height_max_mm": 3.15,
                "drop_max_mm": 1.65, "opening_s": .52}
CUT_WARNING_N = 4.4
DUST_CUT=[[(-.051,.0015),(-.032,.007),(-.009,.0185)],
                      [(-.009,.007),(.0045,.007)],
                      [(.0045,.022),(.012,.027),(.041,.027),(.051,.0015)]]
BOX_X, BOX_Y, BOX_H = .075, .060, .048

def make_spec(seed, variant=None):
    rng = np.random.default_rng(89000 + int(seed))
    free = [round(float(rng.uniform(6, 10)), 2), round(float(rng.uniform(22, 30)), 2)]
    rng.shuffle(free)
    return {"seed": int(seed), "task": TASK_ID, "worktop_z": BT, "robot_base": [0., -.32, .812],
            "arms": {"right": {"base": [0., -.32, .812], "station_key": "station"},
                     "left": {"base": [0., .32, .812], "station_key": "station_left"}},
            "station": {"center_xy": [-.05, -.92], "top_z": 1.10, "opening": [.25, .15], "depth": .27},
            "station_left": {"center_xy": [-.05, .92], "top_z": 1.10, "opening": [.25, .15], "depth": .27},
            "origin": [round(.435 + rng.uniform(-.011,.011),5), round(rng.uniform(-.012,.012),5), 1.040],
            "product_xyz": [round(.419 + rng.uniform(-.013,.013),5), round(.260 + rng.uniform(-.014,.014),5), .858],
            "inspection": dict(GAUGE_LIMITS), "damage_allowance_N": .1,
            "clear_top_z": 1.15, "dust_rest_deg": free,
            "hidden": ["dust_rest_deg (springback after the first fold)"]}

def workspace(spec):
    return {"x": [-.40, .95], "y": [-1.10, 1.10], "z": [.795, 1.55]}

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


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
    P = "/World/Bay"; info = {"props": []}
    conc = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + "/Floor", (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, .001, 1.0)
    yellow = A.mat("AisleYellow", (.85, .62, .05), .6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, "BayWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.92, .95, .98))
    A.box(P + "/BackWall", (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, .002, 3.0)
    A.box(P + "/WallBand", (-1.795, 0.0, 1.10), (0.012, 8.0, 0.10), A.mat("WallBand", (.10, .32, .55), .5), .001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_lights(A, spec):
    S.add_rect_lights(A,[("InspectionLamp",(.72,-.23,.79),(.20,.12),145.,5000.)],
                      tuple(spec["origin"]))
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


def solid(A, path, pos, size, material, pm):
    A.box(path + "Vis", pos, size, material, .00045)
    A.collider_box(path + "Col", pos, size, pm, .00018)


def add_bench(A, spec):
    p = ROOT + "/Bench"
    steel = A.mat("BenchPaint", (.14,.23,.27), .42,.45)
    pm = A.pmat("steel", .46,.41)
    solid(A,p+"/RearDeck",(-.065,0,BT-.019),(.54,1.55,.038),steel,pm)
    for side, sign in SIDES:
        solid(A,p+"/Deck"+side,(.48,sign*.51,BT-.019),(.55,.53,.038),steel,pm)
        for i,x in enumerate((-.23,.69)):
            solid(A,p+"/Leg"+side+str(i),(x,sign*.71,BT/2),(.045,.045,BT),steel,pm)
        solid(A,p+"/Riser"+side,(0,sign*.32,BT+.006),(.24,.24,.012),steel,pm)
    x,y,z=spec["product_xyz"]
    solid(A,p+"/PackStand",(x,y,(z+BT)/2),(.110,.110,z-BT),steel,pm)
    return {"opening": [.205,.755,-.245,.245]}


def rot(axis, angle):
    a = math.radians(angle)
    c,s = math.cos(a),math.sin(a)
    if axis == "X":
        return np.array([[1,0,0],[0,c,-s],[0,s,c]])
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])


def body(A, name, xyz, mass, axis="X", angle=0.):
    prim = S.rigid(A, PARTS[name], xyz, 0., mass)
    if name.startswith(("wing_","lip_")):
        UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(1.2e-5,1.2e-5,1.2e-5))
    e = (angle,0.,0.) if axis == "X" else (0.,angle,0.)
    UsdGeom.XformCommonAPI(prim).SetRotate(Gf.Vec3f(*e))
    return PARTS[name]


def panel(A, path, outline, z, mat, pm):
    pts = [(x,y,z+d) for x,y in outline for d in (-GAUGE/2,GAUGE/2)]
    A.make_collider(A.hull(path, pts, mat), pm, .00010)


def add_task(A, sp):
    O = np.array(sp["origin"])
    x,y,z = O
    kraft = A.mat("Kraft", (.61,.37,.17), .83)
    cut = A.mat("FreshCut", (.80,.56,.29), .85)
    dust = A.mat("DustBoard", (.70,.45,.22), .82)
    teal = A.mat("PackingInk", (.035,.28,.26), .7)
    ink = A.mat("ProofInk", (.76,.12,.055), .72)
    metal = A.mat("Frame", (.16,.24,.28), .34,.65)
    pm = A.pmat("boxboard", .32,.27,"min")
    p = ROOT+"/Fixture"
    A.xform(p,O)
    for side,s in SIDES:
        solid(A,p+"/LongWall"+side,(0,s*(Y+.0008),WALL_H/2),(2*X,.0016,WALL_H),kraft,pm)
        solid(A,p+"/EndWall"+side,(s*(X+.0008),0,WALL_H/2),(.0016,2*Y+.0032,WALL_H),kraft,pm)
        solid(A,p+"/Clamp"+side,(0,s*(Y+.006),.032),(2*X+.018,.010,.022),metal,pm)
        solid(A,p+"/EndClamp"+side,(s*(X+.006),0,.032),(.010,2*Y+.002,.022),metal,pm)
        # Optical telltales sit on the clamp, visible from above with the carton loaded.
        lamp = A.mat("CornerLamp"+side, (.08,.08,.08), .45, emissive=(0.,0.,0.))
        A.box(p+"/CornerLamp"+side,(.020,s*(Y+.006),.044),(.012,.009,.003),lamp,.001)
        strip = A.mat("CutLoad"+side, (.12,.12,.12), .45, emissive=(0.,0.,0.))
        A.box(p+"/CutLoad"+side,(-.020,s*(Y+.006),.044),(.032,.007,.003),strip,.001)
        for face, offset in (("In", -.00006), ("Out", .00166)):
            A.box(p+"/ClosedLevel"+side+face,(s*(X+offset),0,CLOSED_LEVEL),
                  (.00012,2*Y,.0004),teal,.00002)
        A.box(p+"/Stripe"+side,(s*(X+.00166),0,.058),(.00012,2*Y,.004),teal,.00005)
        # Narrow shoes outside the four hanging score edges. The centre below is open.
        for i,(xx,yy,ww,dd) in enumerate(((s*(X+.012),0,.006,.036),(0,s*(Y+.012),.038,.006))):
            solid(A,p+"/Shoe"+side+str(i),(xx,yy,-.021),(ww,dd,.008),metal,pm)
            solid(A,p+"/Web"+side+str(i),(xx,yy,.009),(min(ww,.009),min(dd,.009),.052),metal,pm)
        solid(A,p+"/Beam"+side,(-.141,s*(Y+.008),.032),(.16,.014,.018),metal,pm)
        solid(A,p+"/Post"+side,(-.221,s*(Y+.008),(.032+BT-z)/2),(.018,.018,z+.032-BT),metal,pm)
    for name in FLAPS:
        a = SIGNS[name]*90.
        path = body(A,name,O+PIVOTS[name],.006,AXES[name],a)
        if name=="receiver":
            # U-cut with a land beyond the slot on each side to bear on the final flap.
            solid(A,path+"/Heel",(.013,0,0),(.024,.080,GAUGE),cut,pm)
            for side,s in SIDES:
                solid(A,path+"/Rail"+side,(.057,s*.033,0),(.066,.014,GAUGE),cut,pm)
                solid(A,path+"/RailRoot"+side,(.020,s*.026,0),(.010,.012,GAUGE),cut,pm)
                for face in (-1,1):
                    outline=[(u+X,s*v,face*.00068) for u,v in
                             ((-.049,.0395),(-.032,.0355),(-.013,.0267))]
                    A.curve(path+"/Register"+side+("In" if face>0 else "Out"),outline,.00065,teal)
        elif name=="final":
            solid(A,path+"/Leaf",(-.023,0,0),(.043,.078,GAUGE),kraft,pm)
            # Die-cut reliefs beside the tongue let the dust lands nest without
            # doubling the board directly under the slot ends.
            solid(A,path+"/Bridge",(-.054,0,0),(.024,.014,GAUGE),kraft,pm)
            solid(A,path+"/OuterApron",(-.073,0,-.002),(.017,.071,GAUGE),kraft,pm)
            for side,s in SIDES:
                solid(A,path+"/SideBand"+side,(-.056,s*.035,-.001),(.030,.003,GAUGE),kraft,pm)
            # Creased joggle in the tongue lets the shoulders settle on the inside face.
            pts=[(u,v,h+d) for u,h in ((-.053,0.),(-.066,.0075)) for v in (-.0068,.0068) for d in (-.0006,.0006)]
            A.make_collider(A.hull(path+"/Neck",pts,kraft),pm,.0001)
            solid(A,path+"/Head",(-.073,0,.0075),(.016,.0138,GAUGE),cut,pm)
        else:
            s=-1 if name=="dust_n" else 1
            # A relief in the diagonal die cut lets the lip travel without dragging
            # the cut end sideways. The adjacent short land is accessible from inside.
            for i,section in enumerate(DUST_CUT):
                lo,hi=section[0][0],section[-1][0]
                outline=[(lo,-s*.0015),(hi,-s*.0015)]+[(u,-s*d) for u,d in reversed(section)]
                panel(A,path+"/DiagonalCut"+str(i),outline,0,dust,pm)
            A.curve(path+"/OuterRegister",[(.002,-s*.021,-.00068),(.012,-s*.026,-.00068),
                                         (.032,-s*.026,-.00068)],.00070,teal)
            A.box(path+"/Register",(.010,-s*.024,.00067),(.015,.0015,.00014),teal,.00005)
    rr = rot("Y",90.)
    rf = rot("Y",-90.)
    for side,s in SIDES:
        lp=body(A,"lip_"+side,O+PIVOTS["receiver"]+rr@np.array([LIP_X+X,s*LIP_Y,0.]),.0018,"Y",90.)
        # Bevels bear against the arriving shoulder and spread the two slot ends independently.
        pts=[(u,s*v,h) for u in (-.010,.018) for v,h in ((.0035,-.0028),(.011,-.0006),(.011,.0006),(0.,.0006),(0.,-.0001))]
        A.make_collider(A.hull(lp+"/Bevel",pts,cut),pm,.00010)
        wp=body(A,"wing_"+side,O+PIVOTS["final"]+rf@np.array([WING_X-X,s*WING_Y,.0075]),.0020,"Y",-90.)
        solid(A,wp+"/Shoulder",(0,s*WING_R/2,0),(.014,WING_R,GAUGE),cut,pm)
        A.prism(wp+"/TestMark",(0,s*(DOT_Y-WING_Y),MARK_Z),.002,.00012,ink,20)
    prod=body(A,"product",sp["product_xyz"],.55)
    boxmat=A.mat("SparePartsBlue",(.10,.32,.42),.77)
    solid(A,prod+"/Carton",(0,0,.019),(BOX_X,BOX_Y,.038),boxmat,pm)
    # Two narrow recessed channels flank the carrying rib.
    for side,s in SIDES:
        solid(A,prod+"/Rim"+side,(0,s*.025,.044),(BOX_X,.010,.012),boxmat,pm)
    solid(A,prod+"/Grip",(0,0,.044),(.041,.012,.012),cut,pm)
    A.box(prod+"/Label",(BOX_X/2+.00008,0,.020),(.00014,.043,.019),cut,.00005)
    for i,w in enumerate((1,2,1,3,2,1,2)):
        A.box(prod+"/Bar"+str(i),(BOX_X/2+.00018,-.016+i*.003,.020),(.00012,w*.00055,.012),teal,.00004)
    return {"sleeve":p,"product":prod}


def joint(A, name, kind, parent, child, anchor, axis, bounds, stiffness, damping, rest):
    j = kind.Define(A,ROOT+"/Scores/"+name)
    if parent:
        j.GetBody0Rel().SetTargets([Sdf.Path(PARTS[parent])])
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS[child])])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,anchor)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.))
    j.CreateAxisAttr(axis)
    j.CreateLowerLimitAttr(float(bounds[0]))
    j.CreateUpperLimitAttr(float(bounds[1]))
    j.CreateCollisionEnabledAttr(False)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear" if kind==UsdPhysics.PrismaticJoint else "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(stiffness)
    drive.CreateDampingAttr(damping)
    drive.CreateTargetPositionAttr(rest)
    return j


def post_build(H,sp):
    from robodiy_sim import bimanual
    info = dict(bimanual.add_second_arm(H,sp,None))
    stage = H["stage"]
    UsdGeom.Scope.Define(stage,ROOT+"/Scores")
    for name in FLAPS:
        s=SIGNS[name]
        limits=sorted((s*(-4. if name=="final" else -14.),s*92.))
        joint(stage,name,UsdPhysics.RevoluteJoint,None,name,np.array(sp["origin"])+PIVOTS[name],
              AXES[name],limits,.00034,.000035,s*90.)
    for side,s in SIDES:
        joint(stage,"slot_"+side,UsdPhysics.PrismaticJoint,"receiver","lip_"+side,
              (LIP_X+X,s*LIP_Y,0.),"Y",sorted((0.,s*.007)),430.,.45,0.)
        joint(stage,"shoulder_"+side,UsdPhysics.RevoluteJoint,"final","wing_"+side,
              (WING_X-X,s*WING_Y,.0075),"X",sorted((-s*78.,s*1.5)),.0017,.00024,0.)
    return info


def matrix(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def geometry(env):
    state={n:env.part_state(n) for n in PARTS if n!="product"}
    p={n:np.array(v["pos"]) for n,v in state.items()}
    r={n:matrix(v["quat_wxyz"]) for n,v in state.items()}
    ang={}
    for n in FLAPS:
        a=math.atan2(-r[n][2,0],r[n][0,0]) if AXES[n]=="Y" else math.atan2(r[n][2,1],r[n][1,1])
        ang[n]=round(SIGNS[n]*math.degrees(a),3)
    overlap, height, corner, marks = [],[],[],[]
    for side,s in SIDES:
        w,l="wing_"+side,"lip_"+side
        end=p[w]+r[w]@np.array([0.,s*WING_R,0.])
        rel=r[l].T@(end-p[l])
        # The shoulder end spans 14 mm along the lip, which runs from -10 to +18 mm.
        half_span = .007 * abs((r[l].T @ r[w])[0,0])
        spans_lip = rel[0]+half_span >= -.01015 and rel[0]-half_span <= .01815
        overlap.append(round(1000*s*rel[1],3) if spans_lip else 0.)
        height.append(round(1000*rel[2],3))
        mark=p[w]+r[w]@np.array([0.,s*(DOT_Y-WING_Y),MARK_Z])
        marks.append(mark.tolist())
        corner.append(round(1000*(env.spec["origin"][2]+CLOSED_LEVEL-mark[2]),3))
    return ang, overlap,height,corner,marks


def extra_state(env):
    ang,over,h,corner,marks=geometry(env)
    # End of the first bend leaves a permanent set in the crushed score fibres.
    if not hasattr(env,"_creased"):
        env._creased=set()
    for i,n in enumerate(FLAPS):
        if n not in env._creased and ang[n]<=FLAT_DEG:
            drv=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(ROOT+"/Scores/"+n),"angular")
            rest=env.spec["dust_rest_deg"][i-1] if n.startswith("dust") else (0. if n=="receiver" else 8.)
            drv.GetStiffnessAttr().Set(.0018 if n=="receiver" else (.0010 if n.startswith("dust") else .0004))
            drv.GetTargetPositionAttr().Set(SIGNS[n]*float(rest))
            env._creased.add(n)
            env.event("crease_set",flap=n)
    loads=sample_loads(env)
    update_cut_gauges(env, loads["pinned_cut_N"])
    register_damage(env,loads)
    update_lamps(env, over, h, corner, loads["proof_N"])
    return {**loads,"tears":sorted(env._tears),"flap_deg":ang,"lip_overlap_mm":over,"wing_above_lip_mm":h,"corner_drop_mm":corner}


def privileged_observation(env):
    ang,_,_,_,marks=geometry(env)
    # The flush exterior occludes the two undercuts. Only visible marks/score angles are reported.
    return {"fixtures":{"origin":env.spec["origin"],"wall_height":WALL_H,"inner_size":[2*X,2*Y],
                        "score_offsets":PIVOTS,"proof_marks":marks,
                        "product_size":[BOX_X,BOX_Y,.050]},
            "objects":{"product":env.part_state("product"),"flaps":{k:{"sag_deg":v} for k,v in ang.items()}}}


def public_inventory(open_set=True):
    return [{"id":"T00","form":"stock parallel fingers","stroke_mm":[0,80],"grip_force_limit_N":70},
            {"id":"printer","form":"tool station printer","notes":"Two prints shared between the arms."}]


def name_of(p):
    if "/Bench/" in p: return "bench"
    if "/Fixture/" in p: return "frame"
    return None


def CAMERAS(sp):
    return {"overview":MAIN_CAM, "inside":((.452,.008,1.40),(.435,0,1.04),46.),
            "underside":((.61,-.11,.90),(.435,0,1.02),38.),
            "score_edge":((.69,.005,1.018),(.435,0,1.032),42.)}

def is_hand(n):
    return n.startswith(("tool:", "robot:"))


def on_contact_wants(a,b):
    if any(is_hand(n) for n in (a,b)):
        return any(n.startswith(("dust_","wing_")) for n in (a,b))
    return any(n.startswith("dust_") for n in (a,b)) and any(n=="final" or n.startswith("wing_") for n in (a,b))


def near_cut(x, depth):
    # Include the returns at the ends of the relief; the scoring edge at the wall
    # is outside this chain. Point-to-segment distance is in the moving sheet.
    if depth<.005 or not -.035<x<.045:
        return False
    previous=DUST_CUT[0][0]
    for segment in DUST_CUT:
        for u,v in segment:
            x0,y0=previous
            dx,dy=u-x0,v-y0
            d2=dx*dx+dy*dy
            if d2:
                t=min(1.,max(0.,((x-x0)*dx+(depth-y0)*dy)/d2))
                if (x-x0-t*dx)**2+(depth-y0-t*dy)**2<.0045**2:
                    return True
            previous=(u,v)
    return False


def cut_body(env, collider):
    # The public contact name combines both fingers. Keep their physical
    # identities here so opposed jaws cannot cancel each other at the cut.
    if collider not in env._cut_bodies:
        path = str(PhysicsSchemaTools.intToSdfPath(collider))
        name = env.name_of(path)
        jaw = next((p for p in path.split("/") if p in ("panda_leftfinger", "panda_rightfinger")), "")
        env._cut_bodies[collider] = (name, jaw)
    return env._cut_bodies[collider]


def collect_cut_impulses(env):
    step = env.world.current_time_step_index
    if getattr(env, "_cut_step", None) == step:
        return
    env._cut_step = step
    if not hasattr(env, "_cut_bodies"):
        env._cut_bodies = {}
        env._cut_impulses = {}
    # The point hook supplies sorted names without collider order or jaw
    # identity. Read the signed report once for this step, only on dust contact.
    headers, points = env.sim_if.get_contact_report()
    frames = {}
    for header in headers:
        if not header.num_contact_data:
            continue
        (a, jaw_a), (b, jaw_b) = (cut_body(env, c) for c in (header.collider0, header.collider1))
        if a in ("dust_n", "dust_p"):
            dust, other, jaw, sign = a, b, jaw_b, 1.
        elif b in ("dust_n", "dust_p"):
            dust, other, jaw, sign = b, a, jaw_a, -1.
        else:
            continue
        if not is_hand(other) and other != "final" and not other.startswith("wing_"):
            continue
        if dust not in frames:
            pose = env.part_state(dust)
            frames[dust] = np.asarray(pose["pos"]), matrix(pose["quat_wxyz"])
        origin, rotation = frames[dust]
        key = (dust, other, jaw)
        for i in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data):
            point = points[i]
            x, y, _ = (np.array([point.position[k] for k in range(3)]) - origin) @ rotation
            if near_cut(x, abs(y)):
                impulse = sign * np.array([point.impulse[k] for k in range(3)]) @ rotation
                if key not in env._cut_impulses:
                    env._cut_impulses[key] = np.zeros(3)
                env._cut_impulses[key] += impulse


def pinned_cut_loads(impulses):
    from robodiy_sim.env import DT, LOG_EVERY
    loads = []
    for side, _ in SIDES:
        pinned = False
        shear = 0.
        for (dust, other, jaw), impulse in impulses.items():
            if dust != "dust_"+side:
                continue
            force = impulse / (DT * LOG_EVERY)
            if is_hand(other):
                shear += math.hypot(force[0], force[1])
            else:
                pinned |= force[2] > .015
        loads.append(shear if pinned else 0.)
    return np.round(loads, 4).tolist()


def on_contact(env,a,b,points,friction=()):
    if a.startswith("dust_") or b.startswith("dust_"):
        collect_cut_impulses(env)
        return
    if not hasattr(env,"_board_patches"):
        env._board_patches={}
    patch=env._board_patches.setdefault(a+"|"+b,[0.,0.])
    wing=b if is_hand(a) else a
    sign=-1 if wing.endswith("_n") else 1
    state=env.part_state(wing)
    origin=np.asarray(state["pos"])
    R=matrix(state["quat_wxyz"])
    for pos,imp in points:
        # Test the point in the moving sheet, centred on the printed dot.
        x,y,_=(np.asarray(pos)-origin)@R
        size=abs(imp[2])
        if x*x+(y-sign*(DOT_Y-WING_Y))**2<=.00625**2:
            patch[0]+=size
        patch[1]+=size


def sample_loads(env):
    proof,cross=[0.,0.],[0.,0.]
    impulses = getattr(env, "_cut_impulses", {})
    cut = pinned_cut_loads(impulses)
    impulses.clear()
    patches=getattr(env,"_board_patches",{})
    off_dot=[0.,0.]
    weight=0.
    for i,(side,sign) in enumerate(SIDES):
        wing,lip="wing_"+side,"lip_"+side
        for pair,contact in env.contact_tick.items():
            a,b=pair.split("|")
            force=np.array(contact.get("net",(0.,0.,0.)))/8.
            if i==0 and a=="product" and b in PARTS: weight+=force[2]
            if i==0 and b=="product" and a in PARTS: weight-=force[2]
            if {a,b}=={lip,wing}: cross[i]+=abs(force[1])
            if pair not in patches: continue
            local,total=patches[pair]
            if wing in (a,b) and (is_hand(a) or is_hand(b)) and total>0.:
                # Local share of this pair's downward push. Record the rest separately.
                downward=(1 if b==wing else -1)*force[2]
                proof[i]+=downward*local/total
                off_dot[i]+=abs(downward)*(total-local)/total
    patches.clear()
    return {"off_dot_N":np.round(off_dot,4).tolist(),"box_reaction_N":round(weight,4),"proof_N":np.maximum(0.,proof).round(4).tolist(),
            "shoulder_cross_N":np.round(cross,4).tolist(),"pinned_cut_N":cut}


def update_cut_gauges(env, cut):
    """The two fixture gauges feed the move guard and the strips on the clamps."""
    if not hasattr(env, "_cut_strip_state"):
        env._cut_strip_state = ["off", "off"]
        hand_force = env.tool_contact_force

        def guarded_force(*args, **kwargs):
            # Either arm can load the cut while the other holds the board.
            return max(hand_force(*args, **kwargs), env._cut_force_N)

        env.tool_contact_force = guarded_force
    env._cut_force_N = max(cut)
    for i, (side, _) in enumerate(SIDES):
        previous = env._cut_strip_state[i]
        state = "bright" if cut[i] >= CUT_WARNING_N else ("dim" if previous != "off" else "off")
        if state == previous:
            continue
        color = (2., .025, 1.) if state == "bright" else (.38, .006, .19)
        shader = env.stage.GetPrimAtPath(ROOT+"/Looks/CutLoad"+side+"/Surface")
        shader.GetAttribute("inputs:emissiveColor").Set(Gf.Vec3f(*color))
        env._cut_strip_state[i] = state
        if state == "bright":
            env.event("cut_load_warning", side=side, shear_N=cut[i])


def register_damage(env,loads):
    if not hasattr(env,"_load_history"):
        env._load_history=[]
        env._tears=set()
    h=env._load_history
    h.append(loads)
    if len(h)>3: h.pop(0)
    if len(h)<3: return
    for i,(side,sign) in enumerate(SIDES):
        for group,field,limit in (("shoulder_","shoulder_cross_N",9.),("dust_","pinned_cut_N",8.)):
            name=group+side
            if name in env._tears: continue
            median=sorted(r[field][i] for r in h)[1]
            if median<=limit+env.spec["damage_allowance_N"]: continue
            env._tears.add(name)
            prim=env.stage.GetPrimAtPath(ROOT+"/Scores/"+name)
            if group=="shoulder_":
                UsdPhysics.Joint(prim).GetJointEnabledAttr().Set(False)
            else:
                # The cut end loses bending resistance. Fibres at the rest of
                # the score still hold the flap to the wall.
                UsdPhysics.DriveAPI(prim,"angular").CreateMaxForceAttr(.0005)
            env.event("paper_torn",part=name,median_N=median)


def update_lamps(env, overlap, height, drop, proof):
    """Latch a visible warning on the affected clamp if a proved corner stays open."""
    t = float(env.world.current_time)
    limits = env.spec["inspection"]
    if not hasattr(env, "_open_since"):
        env._open_since = [None, None]
        env._lamp = [None, None]
        env._inspection_armed = False
    for i, (side, _) in enumerate(SIDES):
        faults = {}
        if overlap[i] < limits["overlap_min_mm"]:
            faults["overlap_mm"] = overlap[i]
        if not limits["height_min_mm"] <= height[i] <= limits["height_max_mm"]:
            faults["seat_height_mm"] = height[i]
        if drop[i] > limits["drop_max_mm"]:
            faults["corner_drop_mm"] = drop[i]

        color = env._lamp[i]
        if not faults:
            env._open_since[i] = None
            if 3.9 <= proof[i] <= 5.1:
                env._inspection_armed = True
                color = None
        elif env._inspection_armed:
            if env._open_since[i] is None:
                env._open_since[i] = t
            if t - env._open_since[i] >= limits["opening_s"] and color is None:
                color = next(iter(faults))
                env.event("corner_open", side="near" if side == "n" else "far",
                          since_s=round(env._open_since[i], 5), readings=faults, limits=limits)
        if color != env._lamp[i]:
            rgb = {None: (0.,0.,0.), "overlap_mm": (2.,.8,0.),
                   "seat_height_mm": (.06,.2,2.), "corner_drop_mm": (2.,.02,.02)}[color]
            shader = env.stage.GetPrimAtPath(ROOT+"/Looks/CornerLamp"+side+"/Surface")
            shader.GetAttribute("inputs:emissiveColor").Set(Gf.Vec3f(*rgb))
            env._lamp[i] = color

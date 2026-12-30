"""Tilt-in sash with open pivot cams and spring-loaded tilt latches. Lengths in metres."""
from collections import deque
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

ROOT = S.ROOT
TASK_ID = "rehang-the-window-sash"
TITLE = "Rehang a window sash"
GOAL = "Level the balance shoes, rehang the tilted sash, and test its travel before closing it."
LEVEL = "hard"
FRICTION_ANCHORS = True
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
BT, SILL = .86, .892
SIDES = {"left": 1, "right": -1}
SPAN = .152
CAM = ROOT + "/Balances/"
PANEL = ROOT + "/Sash"
LATCH = ROOT + "/Latch/"
PARTS = {"sash": PANEL, **{k+"_cam": CAM+k+"/Cam" for k in SIDES},
         **{k+"_latch": LATCH+k for k in SIDES}}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [CAM, ROOT + "/LatchSlides"]
MAIN_CAM = ((1.20, .93, 1.64), (.31, -.08, 1.04), 29.)
PIP_OFF = (.12, .20, .10)
PIP_FOCAL = 36.
HANDLE = np.array([0., .034, .201])
LATCH_Z = .194
KEEPER_Y = {"left": .064, "right": .018}
FACE_LIMIT_N = 32.
KEEPER_HALF_GAP = .009
KEEPER_LIMIT_N = 12.
SILL_LIMIT_N = 18.
SEAT_FLOOR_Z = -.0055
WITNESS_Z = -.00515
TIP_MARK_X = .01205
REAR_LIP_Y = -.019
CHANNEL_BOTTOM, CHANNEL_TOP = .164, .366
MARK_GRACE_MM = .15  # allowance for reading painted lines and contact settling

def make_spec(seed, variant=None):
    r = np.random.default_rng(seed)
    h = float(r.choice([.060,.072,.084,.096]))
    spec = {"seed": int(seed), "robot_base": [0., 0., .872], "clear_top_z": 1.30,
            "station": {"center_xy": [-.02,-.60], "top_z": 1.18, "opening":[.25,.15], "depth":.27},
            "xy": [float(r.uniform(.403,.427)),float(r.uniform(-.167,-.148))],
            "stand_dy": float(r.uniform(.185,.209)), "sill_z": SILL,
            "seat_m": {"left": h, "right": h + float(r.choice([-1,1])*r.uniform(.012,.036))},
            "breakaway_Nm": {k: float(r.uniform(.24,.28)) for k in SIDES},
            "hidden":["seat_m","breakaway_Nm","keeper_z"]}
    heights = r.choice([.234, .258, .282, .306], 2, replace=False)
    spec["keeper_z"] = {side: SILL + float(height) for side, height in zip(SIDES, heights)}
    return spec

def workspace(spec):
    return {"x":[-.35,.95],"y":[-.80,.85],"z":[.86,1.56]}

def rx(deg):
    a = math.radians(deg)
    return np.array([[1,0,0],[0,math.cos(a),-math.sin(a)],[0,math.sin(a),math.cos(a)]])

def rot(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def rotate(A,path,angle):
    UsdGeom.XformCommonAPI(A.stage.GetPrimAtPath(path)).SetRotate(Gf.Vec3f(angle,0,0))

def solid(A,path,c,size,mat,pm):
    A.box(path,c,size,mat,.0006)
    A.collider_box(path+"Col",c,size,pm,.00018)

def joint(A,form,path,base,link,axis,offset,limits):
    j = form.Define(A.stage,path)
    j.CreateBody0Rel().SetTargets([base])
    j.CreateBody1Rel().SetTargets([link])
    j.CreateAxisAttr(axis)
    j.CreateCollisionEnabledAttr(False)
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float,offset)))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0,0,0))
    j.CreateLowerLimitAttr(float(limits[0]))
    j.CreateUpperLimitAttr(float(limits[1]))
    return j

def drive(j,kind,k,d,target,cap):
    dr=UsdPhysics.DriveAPI.Apply(j.GetPrim(),kind)
    dr.CreateTypeAttr("force")
    dr.CreateStiffnessAttr(k)
    dr.CreateDampingAttr(d)
    dr.CreateTargetPositionAttr(target)
    dr.CreateTargetVelocityAttr(0.)
    dr.CreateMaxForceAttr(cap)
    return dr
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


def add_balance(A,sp,k):
    s = SIDES[k]
    x,y=sp["xy"]
    h=sp["seat_m"][k]
    p=(x+s*SPAN,y,SILL+h+.0055)
    root=CAM+k
    base=_fixed_base_articulation(A,root,p)
    shoe=root+"/Carrier"
    S.rigid(A,shoe,p,0.,.09)
    zinc=A.mat("Zinc",(.46,.48,.48),.32,.78)
    nylon=A.mat("ShoeNylon",(.18,.22,.24),.55)
    pm=A.pmat("bearing",.14,.10)
    solid(A,shoe+"/Back",(s*.0125,0,0),(.005,.027,.030),nylon,pm)
    slide=joint(A,UsdPhysics.PrismaticJoint,root+"/Slide",base,shoe,"Z",(0,0,0),(.002-h,.159-h))
    drive(slide,"linear",400000.,200.,0.,650.)
    cam=PARTS[k+"_cam"]
    S.rigid(A,cam,p,0.,.045)
    # The two driving flats reach down to one seamless seat. The open end has a lead-in.
    solid(A,cam+"/Seat",(0,0,-.0075),(.013,.021,.004),zinc,pm)
    for f in (-1,1):
        yz=[(f*a,b) for a,b in [(.0035,-.0055),(.0105,-.0055),(.0105,.0095),(.0048,.0095),(.0035,.007)]]
        wall=A.hull(cam+("/Near" if f>0 else "/Far"),[(u,v,w) for u in (-.0065,.0065) for v,w in yz],zinc)
        A.make_collider(wall,pm,.00015)
    A.box(cam+"/SeatMark",(-s*.00659,.0062,WITNESS_Z),(.00018,.007,.0006),A.mat("Index",(.96,.62,.12),.4),.00005)
    j=joint(A,UsdPhysics.RevoluteJoint,root+"/Turn",shoe,cam,"X",(0,0,0),(-3.,83.))
    drive(j,"angular",0.,20.,0.,sp["breakaway_Nm"][k])

def add_frame(A,sp):
    x,y=sp["xy"]
    root=ROOT+"/Window"
    A.xform(root,(x,y,SILL))
    paint=A.mat("Enamel",(.83,.88,.86),.36)
    trim=A.mat("TealTrim",(.095,.29,.31),.52)
    pm=A.pmat("jamb",.22,.16)
    # The cap and its rigid support share a seamless collider. The reveal shows the clip.
    A.box(root+"/SillBase",(0,0,-.0195),(.282,.062,.025),paint,.0006)
    A.box(root+"/SillClip",(0,.025,-.005),(.006,.012,.004),trim,.0002)
    A.box(root+"/SillCap",(0,0,-.0015),(.282,.062,.003),paint,.0004)
    A.collider_box(root+"/SillCol",(0,0,-.016),(.282,.062,.032),pm,.00018)
    solid(A,root+"/SillBed",(0,0,-.027),(.364,.061,.010),paint,pm)
    for k,s in SIDES.items():
        p=root+"/"+k
        A.xform(p)
        solid(A,p+"/Foot",(s*.174,0,-.011),(.009,.050,.022),trim,pm)
        solid(A,p+"/Cap",(s*.157,0,.366),(.042,.047,.006),paint,pm)
        solid(A,p+"/ServiceEdge",(s*.171,.018,.083),(.006,.007,.166),paint,pm)
        solid(A,p+"/Outer",(s*.174,0,.183),(.008,.043,.366),trim,pm)
        solid(A,p+"/RearLip",(s*.152,REAR_LIP_Y,.183),(.022,.008,CHANNEL_TOP),paint,pm)
        # An open service window below the inner lip exposes the shoes from indoors.
        centre=sp["keeper_z"][k]-SILL
        plane=KEEPER_Y[k]
        if k=="left":
            # Outboard return of the room-side guide, clear of the moving bolt.
            solid(A,p+"/ReturnWeb",(s*.173,(.018+plane)/2,.265),
                  (.006,plane-.018+.007,.202),trim,pm)
        for label,lo,hi in (("Lower",CHANNEL_BOTTOM,centre-KEEPER_HALF_GAP),
                            ("Upper",centre+KEEPER_HALF_GAP,CHANNEL_TOP)):
            outer=.172 if k=="left" else .165
            solid(A,p+"/Keeper"+label,(s*(.143+outer)/2,plane,(lo+hi)/2),
                  (outer-.143,.007,hi-lo),paint,pm)
        # The folded gauge ear is outboard of the latch path. Its top bisects the opening.
        brass=A.mat("KeeperBrass",(.91,.52,.09),.4,.6)
        solid(A,p+"/GaugeEar",(s*.169,plane+.012,centre-.0015),(.012,.038,.003),brass,pm)
        for i in range(17):
            A.box(p+f"/Graduation{i}",(s*.174,.0216,.015+i*.010),(.005 if i%5 else .008,.0004,.0007),paint,.0001)
    # The cradle bears the room-side faces of the two stiles. Feet stop them sliding down.
    p=ROOT+"/Stand"
    stand=np.array([x,y+sp["stand_dy"],SILL+.041])
    A.xform(p,stand)
    rotate(A,p,-65.)
    cork=A.mat("Cork",(.53,.32,.16),.85)
    pad=A.pmat("rubber",.85,.75)
    for k,s in SIDES.items():
        solid(A,p+"/"+k+"Pad",(s*.109,.013,.094),(.033,.010,.200),cork,pad)
        solid(A,p+"/"+k+"Foot",(s*.109,0,-.016),(.033,.027,.008),trim,pad)
        c=stand+rx(-65)@np.array([s*.109,.020,.140])
        solid(A,ROOT+"/Support/"+k,(c[0],c[1],(c[2]+BT)/2),(.029,.021,c[2]-BT),trim,pad)
    return stand

def add_sash(A,stand):
    b=S.rigid(A,PANEL,stand,0.,.8)
    rotate(A,PANEL,-65.)
    mass=UsdPhysics.MassAPI(b)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0,0,.103))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(.0036,.0088,.0053))
    wood=A.mat("SashIvory",(.89,.83,.68),.48)
    glass=A.mat("FrostedAqua",(.52,.75,.78),.42,.12,opacity=.68)
    metal=A.mat("Hardware",(.48,.53,.54),.3,.8)
    rubber=A.pmat("lift_rail",.91,.8)
    pm=A.pmat("sash",.3,.22)
    for k,s in SIDES.items():
        solid(A,PANEL+"/"+k+"Stile",(s*.130,0,.103),(.020,.016,.230),wood,pm)
    for nm,z in [("Lower",-.001),("Upper",.207)]:
        solid(A,PANEL+"/"+nm,(0,0,z),(.240,.016,.022),wood,pm)
    # The broad snap-in face caps share the frame collider. A reveal at the
    # edge of each cap makes the glazing bead legible from either face.
    bead=A.mat("GlazingBead",(.69,.65,.53),.55)
    for face in (-1,1):
        for edge in (-1,1):
            A.box(PANEL+f"/StileSeam_{face+1}_{edge+1}",(edge*.124,face*.00805,.103),
                  (.0008,.0001,.194),bead)
        for label,z in (("Lower",.006),("Upper",.200)):
            A.box(PANEL+f"/{label}Seam_{face+1}",(0,face*.00805,z),(.249,.0001,.0008),bead)
    solid(A,PANEL+"/Pane",(0,0,.103),(.240,.005,.186),glass,pm)
    for z in (.041,.103,.165):
        A.box(PANEL+"/GlassBand"+str(int(1000*z)),(0,.00254,z),(.238,.0001,.0011),wood,.00005)
    # A continuous lift flange with a four millimetre undercut at either end.
    A.xform(PANEL+"/Rail",HANDLE)
    rotate(A,PANEL+"/Rail",15.)
    p=PANEL+"/Rail"
    solid(A,p+"/RailNeck",(0,0,0),(.051,.031,.010),metal,rubber)
    solid(A,p+"/Flange",(0,0,.007),(.059,.032,.004),wood,rubber)
    solid(A,p+"/Bracket",(0,-.018,0),(.039,.028,.009),metal,rubber)
    for k,s in SIDES.items():
        solid(A,p+"/"+k+"Guard",(s*.043,-.001,0),(.005,.035,.019),wood,pm)
        solid(A,p+"/"+k+"Return",(s*.043,-.020,0),(.005,.025,.010),wood,pm)
        # The flattened dog stands vertical at the service tilt. Cut its four corners back.
        pbar=PANEL+"/"+k+"Pivot"
        A.xform(pbar,(s*SPAN,0,0))
        rotate(A,pbar,65.)
        solid(A,pbar+"/Root",(-s*.011,0,0),(.010,.003,.0015),metal,pm)
        yz=[(-.0027,-.0045),(-.0018,-.0055),(.0018,-.0055),(.0027,-.0045),
            (.0027,.0045),(.0018,.0055),(-.0018,.0055),(-.0027,.0045)]
        dog=A.hull(pbar+"/Dog",[(u,v,w) for u in (-.008,.008) for v,w in yz],metal)
        A.make_collider(dog,A.pmat("flat",.2,.14),.00014)
        A.box(pbar+"/ShoulderLine",(-s*.0081,0,WITNESS_Z),(.0002,.004,.0007),
              A.mat("BarWitness",(.96,.66,.12),.4),.00008)
        # Square tilt bolts enter through the service cutouts in the front keepers.
        c=np.array([s*.138,0,LATCH_Z])
        link=PARTS[k+"_latch"]
        S.rigid(A,link,stand+rx(-65)@c,0.,.014)
        rotate(A,link,-65.)
        xy=[(s*a,b) for a,b in [(-.008,-.006),(.012,-.006),(.012,.006),(-.008,.006)]]
        nylon=A.mat("LatchNylon",(.31,.34,.31),.6)
        tip=A.hull(link+"/Tip",[(a,b,z) for a,b in xy for z in (-.003,.003)],nylon)
        A.make_collider(tip,A.pmat("tip",.12,.08),.00015)
        A.box(link+"/TipMark",(s*TIP_MARK_X,.002,0.),(.00012,.0012,.0012),
              A.mat("BarWitness",(.96,.66,.12),.4),.00005)
        j=joint(A,UsdPhysics.PrismaticJoint,ROOT+"/LatchSlides/"+k,PANEL,link,"X",c,(-.012,0.) if s>0 else (0.,.012))
        drive(j,"linear",180.,1.8,s*.004,3.)

def build_scene(A,spec,backdrop=True):
    mat=A.mat("Maple",(.55,.40,.26),.56)
    pm=A.pmat("table",.48,.42)
    A.collider_box(ROOT+"/Ground",(0,0,-.025),(12,12,.05),pm)
    solid(A,ROOT+"/Bench/Top",(.23,.04,BT-.025),(1.16,.99,.050),mat,pm)
    for i,(x,y) in enumerate([(-.29,-.40),(.75,-.40),(-.29,.48),(.75,.48)]):
        A.box(ROOT+f"/Bench/Leg{i}",(x,y,.41),(.045,.045,.82),mat)
    if backdrop:
        tile=A.mat("Tile",(.70,.77,.76),.4)
        A.box(ROOT+"/Room/Floor",(0,0,-.01),(6,6,.02),tile)
        for i in range(16):
            for j in range(9):
                A.box(ROOT+f"/Room/Tile{i}_{j}",(-1.55,-2.9+i*.36+(j%2)*.18,j*.20+.1),(.024,.357,.197),tile,.0015)
    stand=add_frame(A,spec)
    for k in SIDES:
        add_balance(A,spec,k)
    add_sash(A,stand)
    return {"station":S.add_station(A,spec), "sash":PANEL}

def add_lights(A,spec):
    return S.add_rect_lights(A,[("Daylight",(.45,-.8,2.1),(.7,.8),650.,5400.),
                                ("Ceiling",(.0,.2,2.8),(1.3,1.2),1200.,4400.),
                                ("Fill",(1.25,.78,1.6),(.8,.7),500.,5000.)],(.42,-.09,1.02),dome=(S.SKIES+"/Indoor/hospital_room_4k.hdr",450.,90.))

def CAMERAS(spec):
    return {"overview":MAIN_CAM,"service":((.416,.40,1.08),(.416,-.16,.986),32.),
            "left_window":((.36,.110,1.05),(.569,-.16,.975),50.),
            "right_window":((.45,.110,1.05),(.263,-.16,.975),50.)}

def name_of(p):
    if "/Keeper" in p: return "keeper"
    if "/GaugeEar" in p: return "gauge_ear"
    if "/Window/Sill" in p: return "sill"
    if "/Window/" in p: return "track"
    if "/Balances/" in p: return "shoe"
    if "/Stand/" in p or "/Support/" in p: return "stand"
    if "/Bench/" in p: return "bench"
    return None

def latch_tip(env,k):
    body = env.part_state(k+"_latch")
    return np.asarray(body["pos"]) + rot(body["quat_wxyz"]) @ [SIDES[k]*TIP_MARK_X,.002,0.]

def privileged_observation(env):
    sp=env.spec
    sash=env.part_state("sash")
    return {"objects":{"sash":{"pos":sash["pos"],"quat_wxyz":sash["quat_wxyz"],
                               "size_m":[.280,.016,.230],"pivot_half_span_m":SPAN,
                               "rail_local_xyz":HANDLE.tolist()},
                       **{k+"_latch":{"tip_xyz":latch_tip(env,k).round(6).tolist()} for k in SIDES}},
            "fixtures":{"window_xy":sp["xy"],"sill_z":SILL,"cam_spacing_m":2*SPAN,
                        "channel_inner_half_span_m":.143,"channel_clear_half_depth_m":.012,
                        "cam_face_width_m":.013,"slot_width_m":.007,"slot_floor_to_axis_m":.0055,
                        "rail_flange_width_m":.059,"rail_neck_width_m":.051,"rail_return_m":.004,
                        "rail_rotation_x_deg":15.}}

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



def cam_state(env,k):
    a=env.part_state(k+"_cam")
    r=rot(a["quat_wxyz"])
    return np.array(a["pos"]),r,math.degrees(math.atan2(r[2,1],r[1,1]))

def runtime(env):
    if not hasattr(env,"_window"):
        env._window={}
        for k in SIDES:
            env._window[k]={"braked":True,"med":deque(maxlen=3),"lip_impulse":0.,
                            "nose_impulse":np.zeros(3),"lip_peak":0.,"nose_peak":0.,
                            "damage":False,"center":None,"angle":0.,"partial":False}
    return env._window

def on_contact_wants(n0,n1):
    pair = (n0, n1)
    robot = any(n.startswith(("tool:", "robot:")) for n in pair)
    return (any(k + "_cam" in pair for k in SIDES) and (robot or "sash" in pair)
            or "sash" in pair and (robot or "shoe" in pair or "track" in pair))



def sash_face_contact(env, points):
    """Accumulate the net normal-contact impulse on each broad skin separately."""
    if not points:
        return
    centre, quat = env.parts["sash"].get_world_pose()
    pose = rot(quat)
    local = (np.array([p for p,_ in points]) - centre) @ pose
    impulses = np.array([j for _,j in points])
    x,y,z = local.T
    on_sash = (abs(x) <= .1405) & (z >= -.0125) & (z <= .2185)
    # The glazing is recessed between the two stiles and rails.
    glass = (abs(x) < .120) & (z > .010) & (z < .196)
    surface = np.where(glass, .0025, .008)
    for side in (-1,1):
        face = on_sash & (abs(y-side*surface) <= .001)
        if np.any(face):
            net = impulses[face].sum(axis=0)
            # The platform may report either collider first. Orient this manifold
            # as a push into the skin before combining contacts on that face.
            if side * np.dot(net, pose[:,1]) > 0:
                net = -net
            env._sash_faces[(side+1)//2] += net


def face_load(env):
    if not hasattr(env,"_face_window"):
        if not hasattr(env,"_sash_faces"):
            env._sash_faces = np.zeros((2,3))
        env._face_window = deque(maxlen=3)
        env._face_peak = 0.
    load = round(30 * float(np.linalg.norm(env._sash_faces,axis=1).sum()),3)
    env._sash_faces.fill(0.)
    env._face_window.append(load)
    if len(env._face_window)==3:
        peak = max(env._face_peak,sorted(env._face_window)[1])
        if env._face_peak <= FACE_LIMIT_N < peak:
            env.event("crushed_glazing_bead")
        env._face_peak = peak
    return load


def on_contact(env, n0, n1, points, friction=()):
    """Resolve point impulses relative to the cast lip and the unsupported bar nose."""
    states = runtime(env)
    pair = (n0, n1)
    if "sash" in pair and any(n.startswith(("tool:","robot:")) for n in pair):
        if not hasattr(env,"_sash_faces"):
            env._sash_faces = np.zeros((2,3))
        sash_face_contact(env, points)
    points = (*points, *friction)
    if "sash" in pair:
        for k, st in states.items():
            if not st["partial"]:
                continue
            for pos, impulse in points:
                d = np.asarray(pos) - st["bar"]
                axial = d @ st["axis"]
                if abs(axial) <= .0084 and d @ d - axial**2 < .0066**2:
                    transverse = np.asarray(impulse) - st["axis"] * (st["axis"] @ impulse)
                    st["nose_impulse"] += transverse
        return
    k = next(k for k in SIDES if k + "_cam" in pair)
    st = states[k]
    if st["center"] is None or st["supported"]:
        return
    cx, cy, cz = st["center"]
    for (x, y, z), (ix, iy, iz) in points:
        lip_face = SIDES[k] * (x-cx) < -.0045
        rim = st["r"][1, 2] * (y-cy) + st["r"][2, 2] * (z-cz) > .0075
        if lip_face or rim:
            st["lip_impulse"] += (y-cy) * iz - (z-cz) * iy

def contact_loads(env):
    """Use the same net contact-pair push as the recorder, including zero-load rows."""
    if not hasattr(env, "_trim_loads"):
        env._trim_loads = {name: {"window": deque(maxlen=3), "peak": 0., "broken": False}
                           for name in ("left_latch", "right_latch", "sill")}
    result = {}
    for name, state in env._trim_loads.items():
        pair = ("sash", "sill") if name == "sill" else ("keeper", name)
        key = "|".join(sorted(pair))
        contact = env.contact_tick.get(key)
        load = env._contact_row(contact)["N"] if contact else 0.
        state["window"].append(load)
        if len(state["window"]) == 3:
            state["peak"] = max(state["peak"], sorted(state["window"])[1])
        limit = SILL_LIMIT_N if name == "sill" else KEEPER_LIMIT_N
        if state["peak"] > limit and not state["broken"]:
            env.event("cracked_sill_clip" if name == "sill" else "cracked_tilt_bolt", part=name)
            state["broken"] = True
        result[name] = state["peak"]
    return result


def extra_state(env):
    """Record physical witness marks in each rotating cam frame and loads on their lips."""
    w=runtime(env)
    body=env.part_state("sash")
    p=np.asarray(body["pos"])
    rs=rot(body["quat_wxyz"])
    tilt=math.degrees(math.atan2(rs[2,1],rs[2,2]))
    data={"sash_deg":round(tilt,3),"bottom_z":round(float((p+rs@[0,0,-.012])[2]),6)}
    data["sash_face_N"] = face_load(env)
    data["trim_peak_N"] = contact_loads(env)
    for k,s in SIDES.items():
        st=w[k]
        c,r,a=cam_state(env,k)
        st.update(center=c,r=r,angle=a)
        start=SILL+env.spec["seat_m"][k]+.0055
        # Brake backlash: it releases after twelve degrees and re-engages within five.
        braked= a<=5. if not st["braked"] else a<12.
        if braked != st["braked"]:
            dr=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(CAM+k+"/Slide"),"linear")
            dr.GetStiffnessAttr().Set(400000. if braked else 20.)
            dr.GetDampingAttr().Set(200. if braked else 18.)
            dr.GetTargetPositionAttr().Set(float(c[2]-start) if braked else .45)
            dr.GetMaxForceAttr().Set(650. if braked else 4.9)
            env.event("shoe_brake",side=k,engaged=braked)
            st["braked"]=braked
        bar=p+rs@np.array([s*SPAN,0,0])
        d=r.T@(bar-c)
        # Compare the painted shoulder and seat along the slot, including the bar's tilt.
        shoulder = bar + rs @ rx(65.) @ [-s*.0081, 0., WITNESS_Z]
        shoulder_mm = 1000 * ((shoulder-c) @ r[:,2] - WITNESS_Z)
        seat_z = c[2] + r[2,2] * SEAT_FLOOR_Z
        lt=latch_tip(env,k)
        x,y=env.spec["xy"]
        grace = MARK_GRACE_MM / 1000
        in_channel = (REAR_LIP_Y+.004-grace <= lt[1]-y <= KEEPER_Y[k]-.0035+grace
                      and CHANNEL_BOTTOM-grace <= lt[2]-SILL <= CHANNEL_TOP+grace)
        insertion=1000*(s*(lt[0]-x)-.143) if in_channel else 0.
        supported=(abs(d[0])*1000 <= 6.+MARK_GRACE_MM and abs(d[1])*1000 <= 1.5+MARK_GRACE_MM
                   and abs(shoulder_mm) <= 1.+MARK_GRACE_MM)
        st.update(supported=supported, bar=bar, axis=rs[:,0])
        st["partial"]=bool(not supported and abs(d[0])<.015 and abs(d[1])<.021 and -.003<d[2]<.021)
        st["med"].append((abs(st["lip_impulse"])*30.,float(np.linalg.norm(st["nose_impulse"]))*30.))
        st["lip_impulse"]=0.
        st["nose_impulse"][:]=0.
        if len(st["med"])==3:
            lip,nose=map(sorted,zip(*st["med"]))
            st["lip_peak"]=max(st["lip_peak"],lip[1])
            st["nose_peak"]=max(st["nose_peak"],nose[1])
        lip_peak = round(st["lip_peak"],5)
        nose_peak = round(st["nose_peak"],3)
        damaged=lip_peak>.18 or nose_peak>18.
        if damaged and not st["damage"]:
            env.event("damaged_insert" if lip_peak>.18 else "bent_pivot",side=k)
        st["damage"] = damaged
        data[k]={"height":round(float(c[2]),6),"seat_z":round(float(seat_z),6),
                 "cam_deg":round(a,3),"braked":braked,
                 "bar_z":round(float(bar[2]),6),"err_mm":np.round([1000*d[0],1000*d[1],shoulder_mm],3).tolist(),
                 "tip_room_mm":round(1000*float(lt[1]-y),3),
                 "tip_to_keeper_mm":round(1000*float(lt[1]-y-KEEPER_Y[k]),3),
                 "tip_above_gate_mm":round(1000*float(lt[2]-env.spec["keeper_z"][k]),3),
                 "tip_overlap_mm":round(1000*float(s*(lt[0]-x)-.143),3),
                 "latch_mm":round(float(insertion),3),"seated":bool(supported),
                 "lip_Nm":lip_peak,"nose_N":nose_peak,
                 "broken":bool(damaged)}
    return data

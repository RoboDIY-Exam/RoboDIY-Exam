"""Service fixture for measuring the sweep of a flat beater on its fitted bowl."""
import math
from collections import deque
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema, PhysicsSchemaTools
from robodiy_sim import author as S

TASK_ID = 'adjust-the-flat-beater'
TITLE = 'Adjust the flat beater of a stand mixer'
GOAL = 'Fit the replacement beater and set its clearance to the fitted bowl.'
LEVEL = 'hard'
TOOL_NAMES = {'T00': 'stock fingers'}
ROOT = S.ROOT
M = ROOT + '/Mechanism/'
PARTS = {n: ROOT + '/' + n.title() for n in ('slide', 'head', 'wheel', 'beater', 'screw', 'thin', 'thick', 'thin_tab', 'thick_tab')}
PARTS['screw'] = ROOT + '/Thread/Screw'
SEALABLE = {n: False for n in PARTS}
# Bayonet carries the sprung retainer and compliant cross-slot bridge. StopThread drives HeadStop through the crown.
DECLARED_JOINTS = [M, ROOT + '/Thread/']
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
BT = 0.78
MAIN_CAM = ((1.24, -1.1, 1.53), (0.32, -0.14, 0.89), 27.0)
PIP_OFF = (0.11, -0.17, 0.18)
PIP_FOCAL = 50.0
HDRI = S.TEX + '/polyhaven/empty_warehouse_01_2k.hdr'
FAST_CONTACTS = True
IK_SMOOTH = True
R = 0.036
BOWL_Z = BT + 0.062
HUB_Z = BOWL_Z + 0.094
TIP_Z = -0.0925
POCKET_Z = 0.002
ARM = 0.155
OPEN = 9.0
SEAT = 48.0
LEAF_L = 0.108
THICKNESS = {'thin': 0.0014, 'thick': 0.002}

def make_spec(seed, variant=None):
    rng = np.random.default_rng(5910 + int(seed))
    x, y = (0.485 + rng.uniform(-0.012, 0.012), -0.055 + rng.uniform(-0.012, 0.012))
    spec = {"seed":int(seed),"task":TASK_ID,"robot_base":[0,0,BT+.008],"center":[x,y],"clear_top_z":1.035,
            "station":{"center_xy":[-.02,-.60],"top_z":1.10,"opening":[.25,.15],"depth":.27},
            "mount":float(rng.uniform(-.0015,.0015)), "quadrant":int(rng.integers(4)), "rise":float(rng.uniform(.0009,.0012)),
            "entry":float(rng.uniform(.0037,.0095)),"slot_clock_deg":int(rng.choice([45, 90, 135, 0])),
            "hidden":["mount","quadrant","rise","entry","slot_clock_deg","cam_rise"]}
    # Inserts share the same external flats. The internal bayonet track may
    # climb, run level, or descend as the pin turns toward the drop pocket.
    family = int(rng.uniform(0, 3)) - 1
    spec['cam_rise'] = family * float(rng.uniform(.0034, .0040))
    if family < 0:
        # Keep a real drop into the 2 mm pocket, even on the descending insert.
        spec['entry'] = .0065 + (spec['entry'] - .0037) * (.0030 / .0058)
    return spec

def workspace(spec):
    return {'x': [-0.35, 0.95], 'y': [-0.8, 0.85], 'z': [0.775, 1.56]}

def add_backdrop(A, spec):
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
    P = '/World/Bay'
    info = {'props': []}
    conc = S.TEX + '/concrete_floor_worn_001/concrete_floor_worn_001'
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + '/Floor', (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, 0.001, 1.0)
    yellow = A.mat('AisleYellow', (0.85, 0.62, 0.05), 0.6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, 'BayWall', S.GENERATED + '/wall_paint.png', rough=0.85, tint=(0.92, 0.95, 0.98))
    A.box(P + '/BackWall', (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, 0.002, 3.0)
    A.box(P + '/SideWall', (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, 0.002, 3.0)
    A.box(P + '/WallBand', (-1.795, 0.0, 1.1), (0.012, 8.0, 0.1), A.mat('WallBand', (0.1, 0.32, 0.55), 0.5), 0.001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info['props'].append({name: S.add_ref_prop(A, P + '/' + name, f'{S.SIMREADY}/{asset}/{asset}.usd', xy, yaw)})
        except Exception as e:
            info['props'].append({name: f'skipped: {e}'})
    # parts rack with small enclosures and DIN-rail boxes (visual)
    rack = A.mat('RackBlue', (0.1, 0.24, 0.46), 0.45, 0.3)
    grey = A.mat('BoxGrey', (0.62, 0.64, 0.61), 0.5)
    rx, ry = (1.3, 0.95)
    A.box(P + '/Rack/Frame', (rx, ry, 0.7), (0.5, 1.1, 1.4), rack, 0.004)
    for k in range(3):
        A.box(P + f'/Rack/Shelf{k}', (rx - 0.01, ry, 0.3 + 0.42 * k), (0.48, 1.06, 0.02), grey, 0.002)
        for m in range(3):
            A.box(P + f'/Rack/Box{k}_{m}', (rx - 0.02, ry - 0.34 + 0.34 * m, 0.4 + 0.42 * k), (0.3, 0.22, 0.17), grey, 0.003)
    lamp = A.mat('HighBayGlow', (0.95, 0.95, 0.95), 0.3, 0, emissive=(8.0, 8.0, 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f'/HighBay{x:+.1f}'.replace('.', 'p').replace('+', 'P').replace('-', 'M'), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, 0.003)
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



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
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def vec(x):
    return Gf.Vec3f(*map(float, x))

def rz(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0, 0, math.sin(a))

def matrix(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def box(A, path, at, size, mat, pm=None, skin=0.00015):
    A.box(path, at, size, mat, 0.0006)
    if pm:
        A.collider_box(path + 'Collision', at, size, pm, skin)

def rod(A, path, a, b, width, mat, pm):
    a, b = (np.array(a), np.array(b))
    dy = np.array([0, width / 2, 0])
    cross = np.cross(b - a, dy)
    cross *= width / (2 * np.linalg.norm(cross))
    h = A.hull(path, [p + i * dy + j * cross for p in (a, b) for i in (-1, 1) for j in (-1, 1)], mat)
    A.make_collider(h, pm, 0.0001)

def build_scene(A, sp, backdrop=True):
    if backdrop:
        add_backdrop(A, sp)
    x, y = sp['center']
    metal = A.mat('BrushedSteel', (0.53, 0.61, 0.65), 0.29, 0.77)
    red = A.mat('CherryEnamel', (0.46, 0.033, 0.042), 0.23, 0.32)
    dark = A.mat('Graphite', (0.052, 0.059, 0.064), 0.42, 0.35)
    white = A.mat('IvoryEnamel', (0.89, 0.85, 0.7), 0.21, 0.25)
    gold = A.mat('IndexBrass', (0.92, 0.56, 0.12), 0.32, 0.65)
    pm = A.pmat('machine', 0.4, 0.34)
    smooth = A.pmat('gauge_steel', 0.13, 0.1, combine='min')
    grip = A.pmat('grip', 0.87, 0.81)
    P = ROOT + '/Bench'
    box(A, P + '/Counter', (0.28, 0, BT - 0.022), (1.23, 1.22, 0.044), A.mat('Beech', (0.53, 0.34, 0.18), 0.48), pm)
    for i, (a, b) in enumerate([(-0.25, -0.52), (0.81, -0.52), (-0.25, 0.52), (0.81, 0.52)]):
        box(A, P + '/Leg' + str(i), (a, b, BT / 2 - 0.025), (0.05, 0.05, BT - 0.05), dark)
    A.collider_box(ROOT + '/Ground', (0, 0, -0.025), (10, 10, 0.05), pm)
    S.add_station(A, sp)
    P = ROOT + '/Mixer'
    box(A, P + '/Foot', (x - 0.012, y + 0.053, BT + 0.012), (0.27, 0.34, 0.024), red, pm)
    box(A, P + '/Pedestal', (x, y + ARM + 0.015, BT + 0.083), (0.071, 0.052, 0.125), red, pm)
    # The cutaway inspection bowl has a continuous inclined floor and a coplanar feed table.
    a = math.pi / 2 * sp['quadrant']
    slope = sp['rise'] / R * np.array([math.cos(a), math.sin(a)])
    def floor(u, v):
        return BOWL_Z + sp['mount'] + np.dot(slope, [u, v])
    B = P + '/Bowl'
    poly=[(-.225,-.125),(-.20,-.174),(.00,-.174),(.082,-.077),(.098,-.037),(.098,.037),(.066,.091),(.0,.103),(-.215,.103)]
    pts = [[x + u, y + v, floor(u, v) + dz] for u, v in poly for dz in (-0.005, 0)]
    A.make_collider(A.hull(B + '/PolishedBed', pts, metal), smooth, 3.5e-05)
    for i in range(36):
        ang = i * 10
        # A broad left-hand cutout admits the leaves, including at both side marks.
        if 126 <= ang <= 234:
            continue
        pts = []
        for j in (-5.05, 5.05):
            c, s = (math.cos(math.radians(ang + j)), math.sin(math.radians(ang + j)))
            for rr, z in ((0.081, -0.003), (0.087, 0.036), (0.089, 0.036), (0.084, -0.003)):
                pts.append([x + rr * c, y + rr * s, floor(rr * c, rr * s) + z])
        A.make_collider(A.hull(B + '/Rim%02d' % i, pts, metal), smooth, 0.0001)
    # A rolled splash visor above the feed port keeps a hand away from the moving paddle.
    # Its underside leaves room for a cranked holder at the far witness mark.
    box(A, B + '/FeedVisor', (x - 0.057, y, BOWL_Z + 0.069), (0.031, 0.102, 0.005), metal, pm)
    # A flush, independently powered bowl-load indicator on the inspection visor.
    panel = (x - .057, y - .036, BOWL_Z + .0717)
    A.box(B + '/LoadPanel', panel, (.021, .022, .0004), dark, .0002)
    for name, size, color in (('ContactDot', (.009, .009, .0004), (1., .53, .02)),
                              ('StopBar', (.018, .007, .0004), (1., .025, .008))):
        lamp = A.box(B + '/' + name, (panel[0], panel[1], panel[2] + .0004), size,
                     A.mat(name, color, .35, emissive=color), .0002)
        UsdGeom.Imageable(lamp).MakeInvisible()
    # A separate blue telltale stores a shaft-load warning until the hub is released.
    shaft_panel = (panel[0], panel[1] + .028, panel[2])
    A.box(B + '/TorquePanel', shaft_panel, (.021, .022, .0004), dark, .0002)
    blue = A.mat('TorqueWarning', (.08, .35, 1.), .35, emissive=(.08, .35, 1.))
    lamp = A.box(B + '/TorqueLight', (shaft_panel[0], shaft_panel[1], shaft_panel[2] + .0004),
                 (.013, .013, .0004), blue, .0002)
    UsdGeom.Imageable(lamp).MakeInvisible()
    clip_panel = (panel[0], panel[1] + .056, panel[2])
    A.box(B + '/RetainerPanel', clip_panel, (.021, .022, .0004), dark, .0002)
    white_light = A.mat('RetainerWarning', (.95, .95, .95), .35, emissive=(1., 1., 1.))
    lamp = A.box(B + '/RetainerLight', (clip_panel[0], clip_panel[1], clip_panel[2] + .0004),
                 (.007, .018, .0004), white_light, .0002)
    UsdGeom.Imageable(lamp).MakeInvisible()
    # The service witness shows deflection of the bridge and arrival in the drop pocket.
    for name, dy, color in (('BridgeLight', .009, (1., .06, .48)), ('PocketLight', -.009, (.05, .90, .16))):
        lamp = A.box(B + '/' + name, (panel[0], clip_panel[1] + dy, panel[2] + .0006),
                     (.016, .003, .0004), A.mat(name, color, .35, emissive=color), .0001)
        UsdGeom.Imageable(lamp).MakeInvisible()
    for i, sgn in enumerate((-1, 1)):
        box(A, B + '/VisorStay%d' % i, (x - 0.053, y + sgn * 0.051, BOWL_Z + 0.038), (0.009, 0.004, 0.062), metal, pm)
    A.prism(P + '/BowlLock', (x, y, BT + 0.041), 0.063, 0.033, dark, 48)
    for i in range(4):
        c, s = (math.cos(i * math.pi / 2), math.sin(i * math.pi / 2))
        A.box(B+"/Mark%d"%i,(x+.070*c,y+.070*s,floor(.070*c,.070*s)+.00015),
              (.002 if i%2 else .010,.010 if i%2 else .002,.00025),gold,.00005)
    # The outboard columns support the inspection gearbox; the jaws enter the open shaft guard.
    for name, mass in (('slide', 0.6), ('head', 0.45), ('wheel', 0.18), ('beater', 0.095)):
        S.rigid(A, PARTS[name], (x, y, HUB_Z), -SEAT if name == 'beater' else 0.0, mass)
    box(A, PARTS['slide'] + '/Bearing', (0, ARM, 0.014), (0.085, 0.036, 0.033), dark, pm)
    H = PARTS['head']
    box(A, H + '/Casting', (0, 0.102, 0.018), (0.06, 0.12, 0.037), red, pm)
    crown = []
    for yy, rr in ((0.044, 0.7), (0.054, 1.0), (0.145, 1.0), (0.161, 0.72)):
        for j in range(13):
            a = math.pi * j / 12
            crown.append([0.032 * rr * math.cos(a), yy, 0.034 + 0.02 * rr * math.sin(a)])
    A.make_collider(A.hull(H + '/MotorCowl', crown, red), pm, 0.00025)
    box(A, H + '/TrimRight', (0.0303, 0.106, 0.028), (0.0012, 0.102, 0.003), metal)
    for i in range(5):
        box(A, H + '/Vent%d' % i, (0.0308, 0.124 + i * 0.005, 0.021), (0.0014, 0.0018, 0.007), dark)
    A.prism(H + '/SpeedKnob', (0.033, 0.105, 0.011), 0.008, 0.006, dark, 24, axis='X')
    box(A, H + '/Bridge', (0, 0.047, 0.014), (0.05, 0.035, 0.022), red, pm)
    box(A, H + '/Lever', (0.044, 0.088, 0.018), (0.081, 0.015, 0.008), red, pm)
    box(A, H + '/Thumb', (0.087, 0.088, 0.018), (0.026, 0.025, 0.008), gold, pm)
    # Outboard clutch on the wheel, four drive sockets at 90 degrees.
    W = PARTS['wheel']
    S.ring_colliders(A, W + '/Guard', (0, 0), 0.016, 0.022, 0.0, 0.03, pm, 24, skip=lambda a: 248 < a < 291, visual_mat=dark)
    S.ring_colliders(A, W + '/Sill', (0, 0), 0.016, 0.022, 0, 0.004, pm, 24, skip=lambda a: not 248 < a < 291, visual_mat=dark)
    WHEEL_R = 0.053
    for k in range(4):
        c, s = (round(math.cos(k * math.pi / 2)), round(math.sin(k * math.pi / 2)))
        box(A,W+"/Spoke%d"%k,(.034*c,.034*s,.002),
            (.034 if c else .009,.034 if s else .009,.006),metal,pm)
        for j,(dx,dy,sx,sy) in enumerate([(-.009,0,.004,.022),(.009,0,.004,.022),(0,-.009,.014,.004),(0,.009,.014,.004)]):
            box(A, W + '/Socket%d_%d' % (k, j), (WHEEL_R * c + dx, WHEEL_R * s + dy, 0.01), (sx, sy, 0.019), dark, pm)
        A.box(W + '/Index%d' % k, (WHEEL_R * c + 0.009, WHEEL_R * s, 0.0197), (0.003, 0.009, 0.0003), gold, 0.0001)
    # The pin and mouth can be sighted down the guard or through its service window.
    # The flattened sides of the hub keep the lift jaws from slipping on a round collar.
    T = PARTS['beater']
    # The lower collar has a through bore. A matching L-cut in the near cheek
    # exposes the tip of the real shaft pin as it reaches each branch of the track.
    for sign in (-1, 1):
        box(A, T + '/Side%d' % (sign + 1), (sign * 0.0061, 0, 0.006), (0.0028, 0.01, 0.02), white, grip)
    box(A, T + '/Back', (0, 0.006, 0.006), (0.015, 0.002, 0.02), white, grip)
    box(A, T + '/NearLow', (0, -0.006, 0.0028), (0.015, 0.002, 0.0136), white, grip)
    box(A, T + '/NearRight', (0.0044, -0.006, 0.0128), (0.0062, 0.002, 0.0064), white, grip)
    box(A, T + '/NearLip', (-0.0038, -0.006, 0.0148), (0.0048, 0.002, 0.0024), white, grip)
    for j in (-1, 1):
        if j == 1:
            box(A, T + '/BackEar', (0, j * 0.0067, 0.014), (0.014, 0.003, 0.003), white, grip)
        else:
            box(A, T + '/LipEar', (0.0045, j * 0.0067, 0.014), (0.005, 0.003, 0.003), white, grip)
    A.prism(W + '/Shaft', (0, 0, 0.018), 0.003, 0.032, metal, 20)
    A.xform(W + '/PinCarrier', (0, 0, 0), -SEAT)
    A.prism(W + '/PinCarrier/Pin', (0, 0, 0.012 + sp['entry']), 0.0011, 0.018, gold, 12, axis='Y')
    A.prism(W + '/PinCarrier/Line', (0, -0.0088, 0.012 + sp['entry']), 0.00065, 0.0014, white, 10, axis='Y')
    rod(A, T + '/Stem', (0, 0, -0.002), (0, 0, -0.029), 0.007, white, pm)
    rod(A, T + '/NearRib', (-0.029, 0, -0.032), (R, 0, TIP_Z + 0.007), 0.0045, white, pm)
    rod(A, T + '/FarRib', (0.037, 0, -0.032), (R, 0, TIP_Z + 0.007), 0.0045, white, pm)
    rod(A, T + '/TopRail', (-0.03, 0, -0.03), (0.039, 0, -0.03), 0.006, white, pm)
    rod(A, T + '/Web', (0, 0, -0.03), (0.019, 0, -0.068), 0.004, white, pm)
    box(A, T + '/Toe', (R, 0, TIP_Z + 0.005), (0.006, 0.008, 0.01), white, smooth, 3.5e-05)
    cable=[(x+.018,y+.17,BT+.043),(x+.085,y+.20,BT+.007),(x+.154,y+.203,BT+.004),(x+.191,y+.156,BT+.004),(x+.166,y+.114,BT+.004)]
    A.curve(P + '/UnpluggedCord', cable, 0.0045, dark)
    box(A, P + '/Plug', (x + 0.164, y + 0.11, BT + 0.006), (0.015, 0.021, 0.01), dark)
    for i in (-1, 1):
        box(A, P + '/PlugPin' + str(i + 1), (x + 0.164 + i * 0.004, y + 0.094, BT + 0.006), (0.0018, 0.014, 0.0038), metal)
    chip = A.box(T + '/EnamelScar', (R + .00305, 0, TIP_Z + .0024), (.00015, .0034, .0032), dark, .0001)
    UsdGeom.Imageable(chip).MakeInvisible()
    add_screw(A, sp, metal, dark, pm)
    for i, (name, t) in enumerate(THICKNESS.items()):
        at = (x - 0.176, y - 0.104 - 0.036 * i, floor(-0.176, -0.104 - 0.036 * i) + 0.006)
        L = PARTS[name]
        U = PARTS[name + '_tab']
        S.rigid(A, L, at, 0, 0.021)
        S.rigid(A, U, at, 0, 0.019)
        box(A, L + '/Feeler', ((LEAF_L - 0.008) / 2, 0, t / 2), (LEAF_L + 0.008, 0.01, t), metal, smooth, 3.5e-05)
        box(A, L + '/Heel', (0, 0, 0.003), (0.016, 0.012, 0.005), metal, pm)
        A.box(L + '/Witness', (LEAF_L - 0.009, 0, t + 5e-05), (0.001, 0.009, 0.0001), dark, 2e-05)
        box(A, U + '/Pickup', (0, 0, 0.014), (0.01, 0.01, 0.014), gold if i else red, grip)
    return {'bowl': 'cutaway service bowl with inclined bed', 'axis_xy': sp['center']}

def add_screw(A, sp, metal, dark, pm):
    x, y = sp['center']
    x += 0.105
    y += 0.13
    z = HUB_Z + 0.008
    P = ROOT + '/Mixer/StopWell'
    S.ring_colliders(A, P, (x, y), 0.0045, 0.013, z - 0.011, z + 0.018, pm, 24, visual_mat=dark)
    box(A, P + '/Stand', (x, y, (z - 0.014 + BT) / 2), (0.028, 0.031, z - 0.014 - BT), dark, pm)
    mech = UsdGeom.Xform.Define(A.stage, ROOT + '/Thread')
    UsdPhysics.ArticulationRootAPI.Apply(mech.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(mech.GetPrim())
    pa.CreateSolverPositionIterationCountAttr(64)
    base = ROOT + '/Thread/Base'
    S.rigid(A, base, (x, y, z), 0, 0.5)
    UsdPhysics.MassAPI.Apply(A.stage.GetPrimAtPath(base)).CreateDiagonalInertiaAttr(vec([0.0001] * 3))
    fix = UsdPhysics.FixedJoint.Define(A.stage, ROOT + '/Thread/FixToWorld')
    fix.CreateBody1Rel().SetTargets([base])
    fix.CreateLocalPos0Attr(vec((x, y, z)))
    P = PARTS['screw']
    S.rigid(A, P, (x, y, z), 0, 0.065)
    # The replaceable slotted crown is clocked independently of the threaded shank.
    P += '/Crown'
    A.xform(P, (0, 0, 0), sp['slot_clock_deg'])
    bronze = A.mat('SpringBronze', (.68, .36, .11), .38, .6)
    for j in (-1, 1):
        box(A, P + '/Cheek' + str(j + 1), (0, j * .00242, -.0021), (.0044, .00234, .003), metal, pm)
        box(A, P + '/Fold' + str(j + 1), (0, j * .00340, -.00035), (.0044, .00038, .0007), bronze, pm, .000035)
        box(A, P + '/Land' + str(j + 1), (0, j * .00242, -.00008), (.0044, .00234, .00016), bronze, pm, .000035)
    scar = A.box(P + '/Crack', (0, .00242, .00008), (.00055, .0022, .00014), dark, .00003)
    UsdGeom.Imageable(scar).MakeInvisible()
    box(A, P + '/SlotFloor', (0, 0, -0.0046), (0.006, 0.006, 0.002), metal, pm)

def joint(st, kind, name, parent, child, p0=(0, 0, 0), p1=(0, 0, 0), q0=None, q1=None, axis=None):
    j = kind.Define(st, M + name)
    if parent:
        j.CreateBody0Rel().SetTargets([PARTS[parent]])
    j.CreateBody1Rel().SetTargets([PARTS[child]])
    j.CreateLocalPos0Attr(vec(p0))
    j.CreateLocalPos1Attr(vec(p1))
    j.CreateLocalRot0Attr(q0 or rz(0))
    j.CreateLocalRot1Attr(q1 or rz(0))
    j.CreateCollisionEnabledAttr(False)
    if axis:
        j.CreateAxisAttr(axis)
    return j

def limit(j, axis, lo, hi):
    lim = UsdPhysics.LimitAPI.Apply(j.GetPrim(), axis)
    lim.CreateLowAttr(lo)
    lim.CreateHighAttr(hi)

def drive(j, axis, k, d, force, target=0.0):
    v = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
    v.CreateTypeAttr('force')
    v.CreateStiffnessAttr(k)
    v.CreateDampingAttr(d)
    v.CreateMaxForceAttr(force)
    v.CreateTargetVelocityAttr(0.0)
    v.CreateTargetPositionAttr(target)
    return v

def post_build(H, sp):
    st = H['stage']
    x, y = sp['center']
    UsdGeom.Scope.Define(st, M.rstrip('/'))
    prism, rev, d6 = (UsdPhysics.PrismaticJoint, UsdPhysics.RevoluteJoint, UsdPhysics.Joint)
    j = joint(st, prism, 'HeadStop', None, 'slide', (x, y, HUB_Z), axis='Z')
    j.CreateLowerLimitAttr(-0.009)
    j.CreateUpperLimitAttr(0.009)
    drive(j, 'linear', 2000000.0, 650, 800.0)
    j = joint(st, rev, 'Hinge', 'slide', 'head', (0, ARM, 0.015), (0, ARM, 0.015), axis='X')
    j.CreateLowerLimitAttr(-OPEN)
    j.CreateUpperLimitAttr(0.0)
    drive(j, 'angular', 0.24, 0.008, 30, -OPEN - 8)
    j = joint(st, rev, 'Carrier', 'head', 'wheel', axis='Z')
    drive(j, 'angular', 0.4, 0.012, 10.0)
    q = Gf.Quatf(math.sqrt(0.5), 0, -math.sqrt(0.5), 0)
    j = joint(st, d6, 'Bayonet', 'wheel', 'beater', q0=rz(-SEAT) * q, q1=q)
    for a in ('transY', 'transZ', 'rotY', 'rotZ'):
        limit(j, a, 1.0, -1.0)
    limit(j, 'transX', -0.0015, 0.014)
    # The lower axial limit becomes the flexible roof of the cross-slot past its mouth.
    bridge = PhysxSchema.PhysxLimitAPI.Apply(j.GetPrim(), 'transX')
    bridge.CreateStiffnessAttr(0.)
    bridge.CreateDampingAttr(0.)
    limit(j, 'rotX', -0.3, SEAT + 0.25)
    drive(j, 'transX', 4.2 / sp['entry'], 7.0, 40.0, 0.0)
    drive(j, 'rotX', 1.0, 0.025, 10.0)
    j = rev.Define(st, ROOT + '/Thread/StopThread')
    j.CreateBody0Rel().SetTargets([ROOT + '/Thread/Base'])
    j.CreateBody1Rel().SetTargets([PARTS['screw']])
    j.CreateAxisAttr('Z')
    j.CreateLowerLimitAttr(-3600.0)
    j.CreateUpperLimitAttr(3600.0)
    drive(j, 'angular', 0.0, 100.0, 0.014)
    for name in THICKNESS:
        j = joint(st, d6, name.title() + 'Spring', name, name + '_tab')
        limit(j, 'transX', -0.008, 0.008)
        limit(j, 'transY', 1.0, -1.0)
        limit(j, 'transZ', -0.004, 0.004)
        for a in ('rotX', 'rotY'):
            limit(j, a, -3.0, 3.0)
            drive(j, a, 0.00012, 2e-05, 0.03)
        limit(j, 'rotZ', 1.0, -1.0)
        drive(j, 'transX', 500.0, 4.0, 15.0)
        drive(j, 'transZ', 230.0, 2.5, 12.0)
    # Adjacent castings are slotted hardware on a common axle. Their fits are the declared
    # joints; non-mating bodies, the entire bowl, both leaves and all tool contacts stay live.
    for n, others in {'slide': ['wheel', 'beater'], 'head': ['beater'], 'thin': ['thin_tab'], 'thick': ['thick_tab']}.items():
        f = UsdPhysics.FilteredPairsAPI.Apply(st.GetPrimAtPath(PARTS[n]))
        f.CreateFilteredPairsRel().SetTargets([PARTS[m] for m in others])
    return {'joints': M}

def name_of(p):
    if '/Mixer/Bowl' in p:
        return 'bowl'
    if '/Mixer/' in p:
        return 'base'
    if '/Bench/' in p:
        return 'bench'

def CAMERAS(sp):
    return {"overview":MAIN_CAM,"shaft":((.50,-.061,1.31),(.485,-.053,.92),36.),
            "stop":((.59,.075,1.26),(.59,.075,.945),32.),
            "witness":((.54,-.33,.89),(.48,-.05,.865),48.),
            "feed":((.18,-.28,1.13),(.43,-.08,.855),34.)}

def pip_focus(env):
    return env.focus if env.focus is not None else env.part_state('beater')['pos']
def yaw(Rm):
    return math.degrees(math.atan2(Rm[1, 0], Rm[0, 0]))

def delta(a, b):
    return (a - b + 180.0) % 360.0 - 180.0

FRICTION_ANCHORS = True

class BowlIndicator:
    """Amber at sustained contact. Red remembers a sweep into that contact until relief."""
    def __init__(self):
        self.samples = deque(maxlen=3)
        self.start = self.trip_screw = None
        self.state = 'off'

    def update(self, latched, raised, angle, screw, push):
        if not latched:
            self.samples.clear()
        else:
            self.samples.append((angle, push))
        loaded = [a for a, n in self.samples if n >= 1.]
        contact = len(self.samples) == 3 and len(loaded) >= 2
        if not contact:
            self.start = None
        elif self.trip_screw is None:
            if self.start is None:
                self.start = loaded[0]
            if abs(loaded[-1] - self.start) > .5:
                self.trip_screw = screw
        if self.trip_screw is not None and raised and screw - self.trip_screw >= 2.9:
            self.trip_screw = None
        self.state = 'red' if self.trip_screw is not None else 'amber' if contact else 'off'

def contact_surface(path):
    if path == PARTS['beater'] + '/ToeCollision':
        return 'toe'
    bowl = ROOT + '/Mixer/Bowl/'
    if path == bowl + 'PolishedBed':
        return 'bed'
    if path.startswith(bowl + 'Rim'):
        return 'rim'
    for leaf in THICKNESS:
        if path == PARTS[leaf] + '/FeelerCollision':
            return leaf
        if path == PARTS[leaf] + '/HeelCollision':
            return leaf + '_heel'
    return ''


def measure_surface_contacts(env, state):
    # The platform combines whole rigid bodies. Keep separate net normal impulses
    # for the enamelled toe and the two blades, excluding the visor and beater ribs.
    step = env.world.current_time_step_index
    if step == state['surface_step']:
        return
    state['surface_step'] = step
    headers, normals, _ = env.sim_if.get_full_contact_report()
    cache = state['surfaces']
    for h in headers:
        if not h.num_contact_data:
            continue
        for collider in (h.collider0, h.collider1):
            if collider not in cache:
                cache[collider] = contact_surface(str(PhysicsSchemaTools.intToSdfPath(collider)))
        a, b = cache[h.collider0], cache[h.collider1]
        if 'toe' in (a, b):
            face, other = 'toe', b if a == 'toe' else a
            if other in ('bed', 'rim'):
                other = 'bowl'
            elif other not in THICKNESS:
                continue
        elif 'bed' in (a, b):
            face = 'bed'
            other = (b if a == 'bed' else a).removesuffix('_heel')
            if other not in THICKNESS:
                continue
        else:
            continue
        total = state['surface_impulses'].setdefault(face + '|' + other, [0., 0., 0.])
        sign = 1. if a == face else -1.  # PhysX gives the normal impulse on collider0.
        for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
            impulse = normals[i].impulse
            for axis in range(3):
                total[axis] += sign * impulse[axis]


def on_contact_wants(a, b):
    if any(n.startswith(('tool:', 'robot:')) for n in (a, b)):
        return 'beater' in (a, b) or 'screw' in (a, b)
    return a in ('beater', 'bowl') and b in ('bowl', 'thin', 'thick')

def on_contact(env, a, b, points, friction=()):
    s = getattr(env, '_mixer', None)
    if not s:
        return
    if not any(n.startswith(('tool:', 'robot:')) for n in (a, b)):
        measure_surface_contacts(env, s)
        return
    if 'screw' in (a, b):
        # Only the upper lands transmit axial load to the unseated split crown.
        # A seated blade bears against the flanks or the solid slot floor below.
        for (_, _, z), impulse in points:
            if z >= s['screw_z'] - .00025 and abs(impulse[2]) >= .7 * math.hypot(*impulse):
                pair = (a, b)
                # Norm of the net normal impulse over the tick, as for pair N.
                # Orient all downward loads alike (the hook sorts the body names).
                sign = 1. if impulse[2] >= 0. else -1.
                total = s['land_impulses'].setdefault(pair, [0., 0., 0.])
                for i in range(3):
                    total[i] += sign * impulse[i]
        return
    if s['clear'] or s['pocket'] or s['clip'] or s['ear'] or s.get('bridge_broken'):
        return
    # The hook supplies sorted names but PhysX signs impulses for collider0.
    # Read the ordered report once per physics step, including friction anchors.
    step = env.world.current_time_step_index
    if step == s['torque_step']:
        return
    s['torque_step'] = step
    headers, normals, anchors = env.sim_if.get_full_contact_report()
    origin, quat = env.parts['wheel'].get_world_pose()
    ox, oy, oz = map(float, origin)
    ax, ay, az = map(float, matrix(quat)[:, 2])
    names = s['collider_names']
    for header in headers:
        if not header.num_contact_data:
            continue
        for collider in (header.collider0, header.collider1):
            if collider not in names:
                names[collider] = env.name_of(str(PhysicsSchemaTools.intToSdfPath(collider)))
        first, second = names[header.collider0], names[header.collider1]
        if first == 'beater' and second.startswith(('tool:', 'robot:')):
            sign = 1.
        elif second == 'beater' and first.startswith(('tool:', 'robot:')):
            sign = -1.
        else:
            continue
        for data, offset, count in ((normals, header.contact_data_offset, header.num_contact_data),
                                    (anchors, header.friction_anchors_offset, header.num_friction_anchors_data)):
            for i in range(offset, offset + count):
                hit = data[i]
                p, impulse = hit.position, hit.impulse
                x, y, z = p[0] - ox, p[1] - oy, p[2] - oz
                u, v, w = impulse[0], impulse[1], impulse[2]
                s['impulse'] += sign * ((y*w-z*v)*ax + (z*u-x*w)*ay + (x*v-y*u)*az)


def extra_state(env):
    sp = env.spec
    def pose(n):
        p = env.part_state(n)
        return (np.array(p['pos']), matrix(p['quat_wxyz']))
    hp, H = pose('head')
    wp, W = pose('wheel')
    bp, B = pose('beater')
    opening = -math.degrees(math.atan2(H[2, 1], H[1, 1]))
    angle = yaw(H.T @ W)
    twist = delta(yaw(W.T @ B), -SEAT)
    up = float((W.T @ (bp - wp))[2])
    screw_pos, screw_frame = pose('screw')
    screw = yaw(screw_frame)
    toe = bp + B @ np.array([R, 0, TIP_Z])
    st = getattr(env, '_mixer', None)
    if st is None:
        st=env._mixer={"raised":True,"clear":False,"pocket":False,"ear":False,"chip":False,
            "torque_step":None,"collider_names":{},"torque_warning":False,"impulse":0.,"torques":[],"loads":[],"screw":screw,"turn":0.,
            "angle":angle,"wheel":0.,"changes":[],"stop":0.,"detent":None,"indicator":BowlIndicator(),
            "on_bridge":False,"bridge_broken":False,"bridge_warning":False,"bridge_history":deque(maxlen=3),
            "clip":False,"crown":False,"clip_history":deque(maxlen=3),
            "crown_history":deque(maxlen=3),"screw_z":screw_pos[2],"land_impulses":{},
            "surface_step":None,"surfaces":{},"surface_impulses":{},"retainer_warning":False}
    def attr(name, axis):
        return UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(M + name), axis)
    def event(kind, **kw):
        st['changes'].append([round(float(env.world.current_time), 3), kind])
        env.event(kind, **kw)
    st['wheel'] += delta(angle, st['angle'])
    st['angle'] = angle
    st['turn'] += delta(screw, st['screw'])
    st['screw'] = screw
    target = np.clip(st['turn'] * 0.0008 / 360, -0.008, 0.008)
    if not st['crown'] and abs(target - st['stop']) > 1e-06:
        attr('HeadStop', 'linear').GetTargetPositionAttr().Set(float(target))
        st['stop'] = target
    raised = st['raised']
    if raised and opening < 4 and st.get('opened'):
        st['raised'] = False
        attr('Hinge', 'angular').GetTargetPositionAttr().Set(1.2)
        event('head_lowered')
    elif not raised and opening > 5:
        st['raised'] = True
        attr('Hinge', 'angular').GetTargetPositionAttr().Set(-OPEN - 8)
        event('head_lifted')
    if opening > OPEN - 1:
        st['opened'] = True
    if raised != st['raised']:
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(ROOT+"/Thread/StopThread"),"angular").GetMaxForceAttr().Set(.014 if st["raised"] else 8.)
    # Light spring-ball indexing at each quadrant; the raised gearbox holds the shaft for fitting.
    det = round(st['wheel'] / 90) * 90
    seated = abs(st['wheel'] - det) < 4.0
    state = ('raised', det) if st['raised'] else ('index' if seated else 'turning', det)
    if state != st['detent']:
        v = attr('Carrier', 'angular')
        v.GetStiffnessAttr().Set(0.4 if st['raised'] else 0.075 if seated else 0.00065)
        v.GetDampingAttr().Set(0.012 if st['raised'] else 0.0025 if seated else 0.00025)
        v.GetTargetPositionAttr().Set(float(det))
        st['detent'] = state
    # Once around the elbow the pin can run in the cross-slot as the hub settles.
    # A wave retaining washer takes the pin load beyond the cross-slot.
    # Match the light spring's force at the knee to avoid a step at first touch.
    intact = not (st['clip'] or st['ear'] or st['bridge_broken'])
    fraction = min(1., max(0., (twist - 8.) / (SEAT - 2. - 8.)))
    track = sp['entry'] + (sp['cam_rise'] * fraction if st['clear'] else 0.)
    compressed = intact and up > track and not st['pocket']
    # Each insert has the same nominal washer preload at the pin line. Its
    # spring seat follows the cam, so gravity alone cannot tear a deep insert.
    rate = 3100. if compressed else 4.2 / sp['entry']
    rest = track - 4.2 / rate
    if st['pocket']:
        rate, rest = 1100., POCKET_Z
    if intact and (rate, rest) != st.get('spring_setting'):
        spring = attr('Bayonet', 'transX')
        spring.GetStiffnessAttr().Set(float(rate))
        spring.GetTargetPositionAttr().Set(float(rest))
        st['spring_setting'] = (rate, rest)
    clear = intact and (up >= sp['entry'] or (st['clear'] and twist > 8) or st['pocket'])
    if intact and not st['pocket'] and clear != st['clear']:
        st['clear'] = clear
        attr('Bayonet', 'rotX').GetStiffnessAttr().Set(0.0 if clear else 1.0)
        attr('Bayonet', 'rotX').GetDampingAttr().Set(0.0006 if clear else 0.025)
    # In the transverse branch a downward pull bears on the thin roof until
    # the pin actually reaches the pocket. The hard entry/pocket stops stay rigid.
    on_bridge = clear and not st['pocket'] and 8 < twist <= SEAT - 2
    if on_bridge != st['on_bridge']:
        j = UsdPhysics.Joint(env.stage.GetPrimAtPath(M + 'Bayonet'))
        flex = PhysxSchema.PhysxLimitAPI(j.GetPrim(), 'transX')
        flex.GetStiffnessAttr().Set(7600. if on_bridge else 0.)
        flex.GetDampingAttr().Set(35. if on_bridge else 0.)
        limit(j, 'transX', track if on_bridge else -.0015, .016)
        st['on_bridge'] = on_bridge
    elif on_bridge and track != st.get('bridge_height'):
        UsdPhysics.LimitAPI(env.stage.GetPrimAtPath(M + 'Bayonet'), 'transX').GetLowAttr().Set(track)
    st['bridge_height'] = track
    if clear and twist > SEAT - 2 and not st['pocket']:
        st['pocket'] = True
        j = UsdPhysics.Joint(env.stage.GetPrimAtPath(M + 'Bayonet'))
        limit(j, 'rotX', SEAT - 0.12, SEAT + 0.12)
        limit(j, 'transX', POCKET_Z - 0.0001, 0.014)
        attr('Bayonet', 'transX').GetTargetPositionAttr().Set(POCKET_Z)
        UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + '/Mixer/Bowl/PocketLight')).MakeVisible()
        event('pin_in_pocket')
    torque = round(abs(st['impulse']) * 30, 4)
    st['impulse'] = 0.0
    # Contact at a land is axial compression. Opposite faces of a seated slot
    # transmit turning torque sideways. Sum the net axial loads per contacting jaw.
    crown_push = round(sum(math.hypot(*v) for v in st['land_impulses'].values()) * 30, 3)
    st['land_impulses'].clear()
    st['screw_z'] = screw_pos[2]
    st['crown_history'].append(crown_push)
    if not st['crown'] and len(st['crown_history']) == 3 and np.median(st['crown_history']) > 10.05:
        st['crown'] = True
        event('stop_crown_split', land_N=crown_push)
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS['screw'] + '/Crown/Crack')).MakeVisible()
    hub_driven = intact and not st['pocket'] and any(
        'beater' in k.split('|') and any(n.startswith(('tool:', 'robot:')) for n in k.split('|'))
        and env._contact_row(v).get('N', 0.) > .005 for k, v in env.contact_tick.items())
    depth_mm = round(1000*up, 3) - 1000*track
    bridge_mm = round(max(0., -depth_mm), 3) if on_bridge and hub_driven else 0.
    st['bridge_history'].append(bridge_mm)
    pink = bridge_mm >= .6 or (st['bridge_warning'] and bridge_mm > 0.)
    if pink != st['bridge_warning']:
        lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + '/Mixer/Bowl/BridgeLight'))
        lamp.MakeVisible() if pink else lamp.MakeInvisible()
        st['bridge_warning'] = pink
        event('bridge_warning', on=pink, deflection_mm=bridge_mm)
    if not st['bridge_broken'] and len(st['bridge_history']) == 3 and np.median(st['bridge_history']) > 1.24:
        st['bridge_broken'] = True
        event('slot_bridge_torn', deflection_mm=bridge_mm)
        UsdPhysics.Joint(env.stage.GetPrimAtPath(M + 'Bayonet')).GetJointEnabledAttr().Set(False)
    clip_mm = round(max(0., depth_mm), 3) if hub_driven else 0.
    st['clip_history'].append(clip_mm)
    # A spring can settle just below the warning line while still compressed.
    clip_warning = clip_mm >= 1. or (st['retainer_warning'] and clip_mm > 0.)
    if clip_warning != st['retainer_warning']:
        lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + '/Mixer/Bowl/RetainerLight'))
        if clip_warning:
            lamp.MakeVisible()
        else:
            lamp.MakeInvisible()
        st['retainer_warning'] = clip_warning
        event('retainer_warning', on=clip_warning, compression_mm=clip_mm)
    if not st['clip'] and len(st['clip_history']) == 3 and np.median(st['clip_history']) > 2.04:
        st['clip'] = True
        event('retainer_unseated', compression_mm=clip_mm)
        UsdPhysics.Joint(env.stage.GetPrimAtPath(M + 'Bayonet')).GetJointEnabledAttr().Set(False)
    surface_N = {key: round(math.hypot(*impulse) * 30, 3)
                 for key, impulse in st['surface_impulses'].items()}
    st['surface_impulses'].clear()
    load = surface_N.get('toe|bowl', 0.)
    indicator = st['indicator']
    previous = indicator.state
    # Match the angles recorded for the service inspection.
    indicator.update(not st['raised'] and abs(round(opening, 3)) <= 1.1, st['raised'],
                     round(st['wheel'], 3), round(st['turn'], 3), load)
    if indicator.state != previous:
        for name, state in (('ContactDot', 'amber'), ('StopBar', 'red')):
            lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + '/Mixer/Bowl/' + name))
            if indicator.state == state:
                lamp.MakeVisible()
            else:
                lamp.MakeInvisible()
        event('bowl_indicator', state=indicator.state, direct_N=load, wheel_deg=round(st['wheel'], 3))
    for leaf in THICKNESS:
        if surface_N.get('bed|' + leaf, 0.) > 0.:
            load += surface_N.get('toe|' + leaf, 0.)
    for field, val in (('torques', torque), ('loads', load)):
        st[field].append(val)
        st[field] = st[field][-3:]
    touching_hub = any('beater' in key.split('|') and
                       any(n.startswith(('robot:', 'tool:')) for n in key.split('|'))
                       for key in env.contact_tick)
    warning = torque >= .15 or (st['torque_warning'] and touching_hub)
    if warning != st['torque_warning']:
        lamp = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + '/Mixer/Bowl/TorqueLight'))
        if warning:
            lamp.MakeVisible()
        else:
            lamp.MakeInvisible()
        st['torque_warning'] = warning
        event('shaft_torque_warning', on=warning, torque_Nm=torque)
    # Use the same small torque and force allowances as the independent record judge.
    if not st['ear'] and len(st['torques']) == 3 and np.median(st['torques']) > .305 and not st['clip']:
        st['ear'] = True
        event('cast_ear_broken')
        j = UsdPhysics.Joint(env.stage.GetPrimAtPath(M + 'Bayonet'))
        j.GetJointEnabledAttr().Set(False)
    if not st['chip'] and len(st['loads']) == 3 and np.median(st['loads']) > 12.005:
        st['chip'] = True
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS['beater'] + '/EnamelScar')).MakeVisible()
        event('enamel_chipped')
    return {"head_deg":round(opening,3),"raised":st["raised"],"hub_lift_mm":round(1000*up,3),"hub_twist_deg":round(twist,2),
        "pocket":st["pocket"],"on_bridge":on_bridge,"bridge_torn":st["bridge_broken"],"pin_clear":clear,"ear_broken":st["ear"],"enamel_chipped":st["chip"],
        "shaft_torque_warning":warning,"lip_Nm":round(torque,4),"enamel_N":round(load,4),"wheel_deg":round(st["wheel"],3),
        "bowl_indicator":indicator.state,"land_N":crown_push,"crown_split":st['crown'],
        "retainer_unseated":st['clip'],"retainer_warning":clip_warning,"surface_N":surface_N,
        "screw_deg":round(st["turn"],3),"toe":toe.round(6).tolist()}

def privileged_observation(env):
    objects = {n: {k: v for k, v in env.part_state(n).items() if k in ('pos', 'quat_wxyz')} for n in PARTS}
    s = getattr(env, '_mixer', {})
    row = env.trace[-1] if env.trace else {}
    return {"objects":objects,"fixtures":{"center":env.spec["center"],"wheel_radius":.053,
        "toe_local":[R,0,TIP_Z],"plate_length":LEAF_L,"gauge_thickness":THICKNESS,
        "shaft_torque_warning":bool(s.get("torque_warning")),
        "retainer_warning":bool(s.get("retainer_warning")),
        "bridge_warning":bool(s.get("bridge_warning")),"pin_line_visible":bool(row.get("pin_clear")),"pin_in_pocket":bool(s.get("pocket")),
        "raised_detent":s.get("raised",True),"tilt_deg":row.get("head_deg",0)}}

def audit_extra(env):
    return {'declared_joint_changes': getattr(env, '_mixer', {}).get('changes', [])}

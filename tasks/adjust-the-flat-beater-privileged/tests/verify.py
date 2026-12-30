"""Independent record judge for the service order. Coordinates are metres, angles degrees."""
import json
import math
import sys
from collections import deque
from itertools import combinations
from pathlib import Path
from statistics import median

STAGES = ['hub hanging in pocket', 'latched sweep surveyed', 'stop adjusted and head relatched', 'done']
TOL={"mark_deg":6.0,"latch_deg":1.0,"hanging_lift_mm":3.0,"thin_m":.0014,"thick_m":.002,
     "dwell_s":.1,"light_push_N":[1.,3.],"ear_Nm":.30,"enamel_N":12.,
     "land_N":10.,"retainer_mm":2.,"bridge_mm":1.2,"median_s":.1,"direct_N":1.,"stop_deg":6.,"adjust_deg":3.,"centerline_mm":5.,
     "final_turn_deg":360.,"hold_s":1.,"still_mm":1.}

# Published values above; allow for the finite stripe, recorded poses and last frame.
FRAME = 1 / 30
TURN_OK = TOL['final_turn_deg'] - 1
ADJUST_OK = TOL['adjust_deg'] - .1
PUSH_MIN, PUSH_MAX = TOL['light_push_N'][0] - .05, TOL['light_push_N'][1] + .05

def axes(q):
    w, x, y, z = q
    return ((1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)),
            (2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)),
            (2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)))

def leaf_at(row, name):
    obj = row['parts'][name]
    d = [a - b for a, b in zip(row['toe'], obj['pos'])]
    return [sum((a * b for a, b in zip(v, d))) for v in axes(obj['quat_wxyz'])]

def robot_contact(row, names):
    return any(any(n.startswith(("tool:","robot:")) for n in k.split("|")) and
               any(n in names for n in k.split("|")) and v.get("F",0)>.005
               for k,v in row["contacts"].items())

def clear_of_sweep(obj, center):
    """Closest projected blade edge to the circular path of the toe's outer corner."""
    x, y = obj['pos'][:2]
    u, v, _ = axes(obj['quat_wxyz'])
    corners = [(x + a*u[0] + b*v[0], y + a*u[1] + b*v[1])
               for a, b in ((-.008, -.005), (.108, -.005), (.108, .005), (-.008, .005))]
    radius = math.hypot(.036 + .003, .004) - .0003
    for (x, y), (xx, yy) in zip(corners, corners[1:] + corners[:1]):
        dx, dy = xx - x, yy - y
        s = ((center[0] - x)*dx + (center[1] - y)*dy) / max(dx*dx + dy*dy, 1e-12)
        s = max(0., min(1., s))
        if math.hypot(x + s*dx - center[0], y + s*dy - center[1]) < radius:
            return False
    return True


def bed_height(spec, x, y):
    cx, cy = spec['center']
    a = spec['quadrant'] * math.pi / 2
    return 0.842 + spec['mount'] + spec['rise'] / 0.036 * ((x - cx) * math.cos(a) + (y - cy) * math.sin(a))


class SweepStop:
    """Reconstruct trips from latched bowl pushes and the unwrapped wheel angle."""
    def __init__(self):
        self.window = deque(maxlen=3)
        self.origin = self.active = self.overrun = None
        self.trips = []

    def sample(self, t, angle, screw, raised, latched, direct):
        if latched:
            self.window.append((direct, angle))
        else:
            self.window.clear()
        loaded = [a for n, a in self.window if n >= TOL['direct_N']]
        if len(self.window) < 3 or len(loaded) < 2:
            self.origin = None
        elif self.active is None:
            if self.origin is None:
                self.origin = loaded[0]
            travel = loaded[-1] - self.origin
            if abs(travel) > .5:  # Ignore detent play, accumulate even a very slow turn.
                self.active = {'t': t, 'wheel_deg': angle, 'screw_deg': screw,
                               'push_N': median(n for n, a in self.window),
                               'direction': 1 if travel > 0 else -1, 'forward_deg': 0.,
                               'relieved_s': None}
                self.trips.append(self.active)
        trip = self.active
        if trip is None:
            return
        if raised and screw - trip['screw_deg'] >= ADJUST_OK:
            trip['relieved_s'] = t
            self.active = None
        elif latched:
            forward = (angle - trip['wheel_deg']) * trip['direction']
            trip['forward_deg'] = max(trip['forward_deg'], round(forward, 3))
            if forward > TOL['stop_deg'] + .25 and self.overrun is None:
                self.overrun = {'t': t, 'wheel_deg': angle, 'forward_deg': round(forward, 3)}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / 'scene_spec.json').read_text())
    audit = json.loads((ep / 'audit.json').read_text())
    stage = [None] * 3
    marks, passes = (set(), set())
    mark_since = previous_mark = None
    survey_setting = proof_setting = None
    recheck = lifted = light = False
    changed = sweep = tf = 0.0
    sweep_start = light_at = gap = last = None
    hold = deque()
    max_lip = max_load = max_retainer = max_crown = 0.0
    retainer, crown = deque(maxlen=3), deque(maxlen=3)
    bridge = deque(maxlen=3)
    max_bridge = 0.
    lost_bridge = lost_clip = False
    lip, load = deque(maxlen=3), deque(maxlen=3)
    # Each gauge reading starts outside the sweep and ends upon withdrawal. It belongs
    # to one mark and one stop setting, even if a leaf is left in the bowl during indexing.
    strokes = {}
    was_outside = {}
    stop = SweepStop()
    with (ep / 'trace.jsonl').open() as fp:
        for line in fp:
            if not line.strip():
                continue
            r = last = json.loads(line)
            t = tf = r['t']
            cs, part = (r['contacts'], r['parts'])
            crown.append(r['land_N'])
            driven = (not r['pocket'] and not r['ear_broken'] and not lost_clip and not lost_bridge and
                      any('beater' in k.split('|') and any(n.startswith(('tool:', 'robot:')) for n in k.split('|'))
                          and v.get('N', 0.) > .005 for k, v in cs.items()))
            fraction = min(1., max(0., (r['hub_twist_deg'] - 8.) / 38.))
            track_mm = 1000 * (spec['entry'] + (spec['cam_rise'] * fraction if r['pin_clear'] else 0.))
            retainer.append(round(max(0., r['hub_lift_mm'] - track_mm), 3) if driven else 0.)
            on_bridge = r['on_bridge']
            bridge.append(round(max(0., track_mm - r['hub_lift_mm']), 3) if driven and on_bridge else 0.)
            lost_bridge = r['bridge_torn']
            lost_clip = r['retainer_unseated']
            if len(crown) == 3:
                max_bridge = max(max_bridge, median(bridge))
                max_crown = max(max_crown, median(crown))
                max_retainer = max(max_retainer, median(retainer))
            lip.append(r['lip_Nm'])
            # Whole-body contact also includes ribs, the visor and its stays.
            if 'surface_N' not in r:
                raise ValueError('This record lacks toe and blade contact measurements. A fresh episode is required.')
            surface = r['surface_N']
            direct = surface.get('toe|bowl', 0.)
            bowl_load = direct
            for name in ('thin', 'thick'):
                if surface.get('bed|' + name, 0.) > 0.:
                    bowl_load += surface.get('toe|' + name, 0.)
            load.append(bowl_load)
            if len(load) == 3:
                max_lip = max(max_lip, median(lip))
                max_load = max(max_load, median(load))

            angle = r['wheel_deg']
            quarter = round(angle / 90)
            latched = not r['raised'] and abs(r['head_deg']) <= TOL['latch_deg'] + .1
            stop.sample(t, angle, r['screw_deg'], r['raised'], latched, direct)

            marked = latched and abs(angle - 90 * quarter) <= TOL['mark_deg'] + .25
            mark = quarter % 4 if marked else None
            if mark != previous_mark:
                mark_since, previous_mark = (t, mark)
            settled = marked and t - mark_since + FRAME >= TOL['dwell_s'] - 1e-5

            if (stage[0] is None and r["raised"] and r["pocket"] and r["hub_lift_mm"] <= TOL['hanging_lift_mm'] + .2
                    and not robot_contact(r, {"beater"})):
                stage[0] = t
            if stage[0] is not None and settled:
                marks.add(mark)
                if stage[1] is None and len(marks) == 4:
                    stage[1], survey_setting = (t, r['screw_deg'])
            if stage[1] is not None:
                if r['raised']:
                    lifted = True
                    changed = max(changed, abs(r['screw_deg'] - survey_setting))
                shifted = recheck and abs(r['screw_deg'] - proof_setting) > TOL['adjust_deg'] + .15
                if r['raised'] or shifted:
                    light = False
                    light_at = None
                    passes.clear()
                    strokes.clear()
                    sweep_start = None
                    recheck = not r['raised']
                    proof_setting = r['screw_deg']
                if latched and lifted and changed >= ADJUST_OK:
                    if stage[2] is None:
                        stage[2] = t
                    proof_setting = r['screw_deg']
                    lifted, recheck = (False, True)

            clear = True
            toe = r['toe']
            radial = axes(part['beater']['quat_wxyz'])[0]
            center = [toe[i] - .036 * radial[i] for i in (0, 1)]
            for n in ('thin', 'thick'):
                toe_push = surface.get('toe|' + n, 0.)
                outside = clear_of_sweep(part[n], center) and toe_push <= .05
                entering = was_outside.get(n, False)
                was_outside[n] = outside
                clear &= outside
                trial = strokes.get(n)
                if outside:
                    if trial and trial['read'] and trial['valid']:
                        if n == 'thin':
                            passes.add(trial['mark'])
                        elif PUSH_MIN <= trial['peak'] <= PUSH_MAX:
                            light, light_at = (True, round(trial['peak'], 3))
                    strokes.pop(n, None)
                    continue
                if not recheck:
                    continue
                if trial is None:
                    trial = strokes[n] = {'mark': mark, 'valid': entering and marked, 'read': False, 'peak': 0.0}
                    if n == 'thick':
                        trial['forces'] = deque(maxlen=3)
                if mark != trial['mark'] or not latched:
                    trial['valid'] = False
                along, across, above = leaf_at(r, n)
                if n == 'thick':
                    trial['forces'].append(toe_push)
                    push = median(trial['forces']) if len(trial['forces']) == 3 else 0.
                    trial['peak'] = max(trial['peak'], push)
                if not trial['valid'] or abs(across) > TOL['centerline_mm']/1000 + .0003:
                    continue
                # At zero support force a blade may be just resting on the bed.
                # Check its underside at the toe and heel before accepting that case.
                u, v, _ = axes(part[n]['quat_wxyz'])
                p = part[n]['pos']
                under = [p[i] + along*u[i] + across*v[i] for i in range(3)]
                if surface.get('bed|' + n, 0.) <= 0. and any(
                        abs(q[2] - bed_height(spec, *q[:2])) > .0005 for q in (p, under)):
                    continue
                # Accept the entire painted stripe plus 0.3 mm of pose uncertainty.
                witness = .108 - .009
                stripe_edge = .0005 + .0003
                if n == 'thick' and along < witness - stripe_edge and above >= -.001:
                    trial['valid'] = False
                if not trial['valid'] or not robot_contact(r, {n, n + '_tab'}):
                    continue
                if n == 'thin':
                    trial['read'] |= settled and -.0083 <= along <= witness + stripe_edge and above >= TOL['thin_m'] - .0003
                elif mark == spec["quadrant"]:
                    # Actual toe-to-blade pressure locates the leading end at the toe.
                    trial['read'] |= (settled and along >= witness - stripe_edge and toe_push > 0.
                                      and PUSH_MIN <= push <= PUSH_MAX)

            if len(passes) == 4 and light and clear and latched:
                if sweep_start is None:
                    sweep_start = angle
                sweep = abs(angle - sweep_start)
            else:
                sweep_start, sweep = (None, 0.0)
            gap = toe[2] - bed_height(spec, *toe[:2])
            released = not robot_contact(r, set(part) | {'bowl', 'base'})
            if r['pocket'] and latched and clear and released and gap >= -.0002 and direct <= .05 and sweep >= TURN_OK:
                hold.append((t, part['beater']['pos'], toe))
                while t - hold[0][0] >= TOL['hold_s'] - 1e-5:
                    hold.popleft()
            else:
                hold.clear()
    # Measure the actual movement of both ends during the final hold. Differencing
    # adjacent poses would amplify a single settling tick into a high speed.
    movement = max((math.dist(a[point], b[point]) for a, b in combinations(hold, 2)
                    for point in (1, 2)), default=0.)
    held = bool(hold) and tf - hold[0][0] + FRAME >= TOL['hold_s'] - 1e-5
    parts = audit.get('parts', {})
    joints = audit.get('joints_referencing_parts', [])
    required = {'slide', 'head', 'wheel', 'beater', 'screw', 'thin', 'thick', 'thin_tab', 'thick_tab'}
    integrity=(set(parts)==required and not audit.get("pose_writes_to_parts_after_reset",1) and
               all(not v["kinematic"] and not v["gravity_disabled"] and v["rigid_body_enabled"] for v in parts.values()) and
               all(j["declared"] and (j["kind"]=="task_mechanism" or not j["enabled"]) for j in joints))
    preds={"blocked_sweep_relieved":{"ok":stop.overrun is None and stop.active is None,
                                     "first_contact":stop.trips[0] if stop.trips else None,
                                     "trips":stop.trips,"overrun":stop.overrun,"open":stop.active is not None},
        "hub_hanging":{"ok":stage[0] is not None},"four_marks_surveyed":{"ok":len(marks)==4,"marks":sorted(marks)},
        "adjusted_and_relatched":{"ok":recheck,"change_deg":round(changed,2)},
        "thin_passes":{"ok":len(passes)==4,"marks":sorted(passes)},
        "thick_stops_at_minimum":{"ok":light,"mark":spec["quadrant"],"push_N":light_at},
        "full_turn_clear":{"ok":sweep>=TURN_OK,"net_deg":round(sweep,2)},
        "released_still_1s":{"ok":held and movement*1000 <= TOL['still_mm'] + .15,
                            "motion_mm":round(movement*1000,3),"gap_mm":round(gap*1000,3) if gap is not None else None},
        "intact_ear":{"ok":max_lip<=round(TOL['ear_Nm'] + .005, 4) and bool(last) and not last["ear_broken"],"median_peak_Nm":round(max_lip,4)},
        "intact_enamel":{"ok":max_load<=TOL['enamel_N'] + .005 and bool(last) and not last["enamel_chipped"],"median_peak_N":round(max_load,3)},
        "intact_retainer":{"ok":max_retainer <= TOL['retainer_mm'] + .04 and bool(last) and not last['retainer_unseated'],
                           "compression_mm":round(max_retainer,3)},
        "intact_slot_bridge":{"ok":max_bridge <= TOL['bridge_mm'] + .04 and bool(last) and not lost_bridge,
                              "deflection_mm":round(max_bridge,3)},
        "intact_stop_crown":{"ok":max_crown <= TOL['land_N'] + .05 and bool(last) and not last['crown_split'],
                             "land_peak_N":round(max_crown,3)},
        "physics_integrity":{"ok":integrity}}
    ok = all((p['ok'] for p in preds.values()))
    stages = [{'name': n, 'ok': t is not None, 't': t} for n, t in zip(STAGES, stage + [tf if ok else None])]
    return {'success': ok, 'predicates': preds, 'stages': stages, 'tolerances': TOL, 'final_time_s': tf}

if __name__ == '__main__':
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result['success'] else 1)

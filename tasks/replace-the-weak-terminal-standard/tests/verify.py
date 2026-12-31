"""Grade the ordered connector work order from measured poses and contact loads."""
import json
import math
import statistics
import sys
from pathlib import Path

import numpy as np


STAGES = ['four contacts measured','weak terminal scrapped','replacement proofed','done']
TOL = {'witness_mm':12.,'band_depth_mm':[8.,11.],'mark_half_width_mm':.12,
       'sound_N':[4.,6.],'weak_N':[1.,2.],'service_travel_mm':9.,'detent_tol_mm':.5,
       'home_mm':.5,'proof_N':[5.,7.],'proof_s':.3,'side_N':6.,
       'stop_yield_N':2.5,'barrel_crush_N':9.,'locked_pull_N':12.,'lance_set_mm':.75,'lance_release_mm':.22,
       'eye_at_stop_mm':.10,'eye_tear_N':5.,'load_window_s':.1,'clear_hold_s':1.,
       'still_mps':.01,'still_radps':.1}


# Same instrument allowances as the live connector. TOL gives nominal limits.
TRAVEL_ALLOWANCE_MM = .02
LOAD_ALLOWANCE_N = .05


def in_load_band(force, bounds):
    lo, hi = bounds
    return lo - LOAD_ALLOWANCE_N <= force <= hi + LOAD_ALLOWANCE_N


def at_home(row,key,seat):
    return math.dist(row['parts'][key]['pos'],seat) <= (TOL['home_mm'] + TRAVEL_ALLOWANCE_MM) / 1000


def strokes(rows,spec):
    """Reconstruct the bench gauge from blade travel and measured forces."""
    scans = []
    armed = None
    for r in rows:
        blade = r['parts']['blade']['pos']
        i = min(range(len(spec['seats'])), key=lambda i: abs(blade[0]-spec['seats'][i][0]))
        seat = spec['seats'][i]
        key = 'spare' if r['spare_slot']==i else 'contact'+str(i+1)
        depth = round(1000*(blade[1]+.035-seat[1]),3)
        flush = abs(r['lock_mm']) <= TOL['detent_tol_mm'] + TRAVEL_ALLOWANCE_MM
        leaves = key+'M' in r['leaves'] and key+'P' in r['leaves']
        if not flush or not at_home(r,key,seat):
            armed = None
            continue
        stop_load = r['blade_stop_N'][4 if key=='spare' else i]
        if stop_load > .005 and depth >= TOL['witness_mm'] - TOL['mark_half_width_mm'] and leaves:
            armed = key
            end, frontier = TOL['band_depth_mm']
            end += TOL['mark_half_width_mm']
            samples = []
        if armed != key:
            armed = None
            continue
        if depth >= frontier:
            continue
        if not leaves:
            armed = None
            continue
        next_depth = max(end, depth)
        samples.append((r['blade_pull_N'],frontier - next_depth))
        frontier = next_depth
        if depth <= end:
            half = sum(distance for _,distance in samples) / 2
            for force,distance in sorted(samples):
                half -= distance
                if half <= 0:
                    scans.append({'slot':i,'part':key,'t':r['t'],'N':force})
                    break
            armed = None
    return scans


def in_scrap(row,spec,key):
    part = row['parts'][key]
    w,x,y,z = part['quat_wxyz']
    R = np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                  [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                  [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    c = np.array(part['pos'])-spec['scrap']
    # Support points of the actual box, web, tail and lance. The long
    # crimp does not fill the empty corners of the assembly's bounding box.
    i = int(key[len('contact'):])-1
    pad_top = spec['lance_height'] - row['lance_mm'][i]*.001
    spans = ((.00385, 0., .018, -.004975, .004975),
             (.0038, .0179, .0189, -.0046, .0046),
             (.0015, .0185, .0285, -.0015, .0015),
             (spec['barrel_widths'][i]/2, .028, .042, -.0023, .0023),
             (.0035, .0275, .0295, -.003, .003),
             (.0035, .0405, .0425, -.003, .003),
             (.0013, .001, .005, pad_top-.0034, pad_top))
    supported = row['contacts'].get('|'.join(sorted([key,'scrap'])),{}).get('N',0.)>.005
    if not supported:
        return False
    for half_x, y0, y1, z0, z1 in spans:
        for x in (-half_x,half_x):
            for y in (y0,y1):
                for z in (z0,z1):
                    point = c + R @ (x,y,z)
                    if abs(point[0]) > .0481 or abs(point[1]) > .0441:
                        return False
    return True


def clear(row):
    if row.get('vacuum') or row.get('attached') or row.get('other_vacuum') or row.get('other_attached') or row.get('other_arm',{}).get('attached'):
        return False
    for pair,v in row['contacts'].items():
        if ('tool:' in pair or 'robot:' in pair) and v.get('N',0.)>.005:
            return False
    return all(np.linalg.norm(p['linvel']) <= TOL['still_mps'] * 1.01 and
               np.linalg.norm(p['angvel']) <= TOL['still_radps'] * 1.01 for p in row['parts'].values())


def verify(ep_dir):
    ep = Path(ep_dir)
    rows = [json.loads(line) for line in (ep/'trace.jsonl').read_text().splitlines() if line.strip()]
    spec = json.loads((ep/'scene_spec.json').read_text())
    audit = json.loads((ep/'audit.json').read_text())
    stage_times = [None]*4
    pred = {}
    required = {'lance_N','lance_mm','eye_axial_N','torn_eye','set_lances','barrel_squeeze_N','buckled_barrels','blade_stop_N','folded_stops'}
    if rows and {'lance_height','barrel_widths'} <= spec.keys() and all(required <= r.keys() for r in rows):
        weak = spec['weak']
        bad = 'contact'+str(weak+1)
        scans = strokes(rows,spec)
        diagnosed = {}
        for scan in scans:
            i, key, f = scan['slot'], scan['part'], scan['N']
            bounds = TOL['weak_N' if i==weak else 'sound_N']
            if key=='contact'+str(i+1) and in_load_band(f, bounds):
                diagnosed.setdefault(i,scan['t'])
        if len(diagnosed)==4: stage_times[0] = max(diagnosed.values())
        pred['1_test_all_four']={'ok':stage_times[0] is not None,'scans':scans}
        originals_ok = all(r['original_engaged'][i]
                           for r in rows for i,seat in enumerate(spec['seats']) if i!=weak)
        released = False
        open_at_release = False
        prev_engaged = True
        service_seen = False
        rear_withdrawal = False
        last_out = 0.
        for r in rows:
            ordered = stage_times[0] is not None and r['t']>=stage_times[0]
            if ordered and r['lock_mm']>=TOL['service_travel_mm']-TOL['detent_tol_mm']-TRAVEL_ALLOWANCE_MM:
                service_seen = True
            engaged = r['original_engaged'][weak]
            pressed = (r['lance_N'][weak] >= 1. - LOAD_ALLOWANCE_N and
                       r['lance_mm'][weak] >= TOL['lance_release_mm'] - TRAVEL_ALLOWANCE_MM)
            if prev_engaged and not engaged:
                open_at_release = ordered and service_seen and r['service_open'] and pressed
            prev_engaged = engaged
            out = r['parts'][bad]['pos'][1]-spec['seats'][weak][1]
            if (open_at_release and not engaged and last_out <= .0015 and out > last_out and out >= .0001
                    and pressed and bad in r.get('tail_touch',[])):
                rear_withdrawal = True
            if engaged: rear_withdrawal = False
            last_out = out
            if r['removed'][weak] and open_at_release and rear_withdrawal: released = True
            if released and originals_ok and in_scrap(r,spec,bad):
                stage_times[1] = r['t']
                break
        pred['2_release_and_scrap']={'ok':stage_times[1] is not None and originals_ok,'sound_originals_engaged':originals_ok}
        peak_stop = peak_squeeze = peak_side = peak_tail = peak_stroke = peak_eye = duration = best = 0.
        start = None
        final = rows[-1]
        for j in range(2,len(rows)):
            r = rows[j]
            win=rows[j-2:j+1]
            # Each damage limit applies to one mouth over the whole window.
            side = max(statistics.median(v['blade_side_N'] if v.get('blade_mouth')==mouth else 0.
                                         for v in win) for mouth in {v.get('blade_mouth') for v in win})
            loads = [statistics.median(v['tail_N'][i] for v in win) for i in range(5)]
            # A force or deflection must persist on the same physical element.
            for i in range(5):
                peak_stop = max(peak_stop, statistics.median(v['blade_stop_N'][i] for v in win))
                peak_squeeze = max(peak_squeeze, statistics.median(v['barrel_squeeze_N'][i] for v in win))
                stroke = statistics.median(v['lance_mm'][i] if v['lance_N'][i]>.005 else 0. for v in win)
                peak_stroke = max(peak_stroke,stroke)
            edge = TOL['eye_at_stop_mm']
            at_flush = statistics.median(-v['eye_axial_N'] if v['lock_mm']<=edge else 0. for v in win)
            at_service = statistics.median(v['eye_axial_N'] if v['lock_mm']>=TOL['service_travel_mm']-edge else 0.
                                           for v in win)
            peak_eye = max(peak_eye,at_flush,at_service)
            peak_side=max(peak_side,side)
            peak_tail=max(peak_tail,*loads)
            if (stage_times[1] is not None and r['t']>=stage_times[1] and
                r['spare_slot']==weak and r['lock_mm']>=TOL['service_travel_mm']-TOL['detent_tol_mm']-TRAVEL_ALLOWANCE_MM and
                at_home(r,'spare',spec['seats'][weak]) and in_load_band(loads[-1], TOL['proof_N'])):
                if start is None: start=max(stage_times[1], rows[j-1]['t'])
                duration = r['t']-start
                best=max(best,duration)
                if duration >= TOL['proof_s']-1e-5 and stage_times[2] is None: stage_times[2]=r['t']
            else: start = None
        pred['3_proof_pull']={'ok':stage_times[2] is not None,'longest_proof_s':round(best,4)}
        retest = next((s for s in scans if s['part']=='spare' and s['slot']==weak and
                       stage_times[2] is not None and s['t']>stage_times[2] and in_load_band(s['N'], TOL['sound_N'])),None)
        # A recorded contact or speed covers the interval ending at that row.
        cutoff = final['t'] - TOL['clear_hold_s']
        last_window = [r for r in rows if r['t'] > cutoff + 1e-5]
        held = (rows[0]['t'] <= cutoff + 1e-5 and
                all(r['parts']['blade']['pos'][1]+.035 <= spec['face'][1] + TRAVEL_ALLOWANCE_MM / 1000 and
                    abs(r['lock_mm']) <= TOL['detent_tol_mm'] + TRAVEL_ALLOWANCE_MM and r['spare_slot']==weak and
                    at_home(r,'spare',spec['seats'][weak]) and
                    all(at_home(r,'contact'+str(i+1),seat) for i,seat in enumerate(spec['seats']) if i!=weak) and in_scrap(r,spec,bad) and clear(r)
                    for r in last_window))
        pred['4_retest_and_leave_clear']={'ok':bool(retest and held),'retest':retest,'clear_and_still_1s':held}
        pred['no_folded_blade_stop']={'ok':peak_stop <= TOL['stop_yield_N'] + LOAD_ALLOWANCE_N and not final['folded_stops'],
                                     'peak_axial_N':round(peak_stop,3), 'damaged':final['folded_stops']}
        pred['no_buckled_barrel']={'ok':peak_squeeze <= TOL['barrel_crush_N'] + LOAD_ALLOWANCE_N and not final['buckled_barrels'],
                                   'peak_squeeze_N':round(peak_squeeze,3), 'damaged':final['buckled_barrels']}
        pred['no_mouth_spread']={'ok':peak_side <= TOL['side_N'] + LOAD_ALLOWANCE_N and not final.get('spread'),'peak_0.1s_median_N':round(peak_side,3)}
        pred['no_folded_shoulder']={'ok':peak_tail <= TOL['locked_pull_N'] + LOAD_ALLOWANCE_N and not final.get('folded'),'peak_0.1s_median_N':round(peak_tail,3)}
        pred['no_lance_set']={'ok':peak_stroke <= TOL['lance_set_mm'] + TRAVEL_ALLOWANCE_MM and not final['set_lances'],
                              'peak_loaded_travel_mm':peak_stroke,'damaged':final['set_lances']}
        pred['no_torn_lock_eye']={'ok':peak_eye <= TOL['eye_tear_N'] + LOAD_ALLOWANCE_N and final['torn_eye'] is None,
                                  'peak_end_load_N':peak_eye,'torn_edge':final['torn_eye']}
        floor = any('floor' in k.split('|') and any(n in r['parts'] for n in k.split('|')) and v.get('N',0.)>.005
                    for r in rows for k,v in r['contacts'].items())
        parts=audit.get('parts',{})
        pred['physics_integrity']={'ok':set(parts)==set(final['parts']) and bool(parts) and not floor and
            all(v.get('rigid_body_enabled',True) and not v['kinematic'] and not v['gravity_disabled'] for v in parts.values())
            and all(j['declared'] and not (j['kind']=='suction' and j['enabled']) for j in audit['joints_referencing_parts'])}
    else:
        pred['record']={'ok':False,'rows':len(rows)}
    ok=all(v['ok'] for v in pred.values())
    if ok: stage_times[-1]=rows[-1]['t']
    return {'success':ok,'predicates':pred,'tolerances':TOL,
            'stages':[{'name':n,'ok':t is not None,'t':t} for n,t in zip(STAGES,stage_times)]}

if __name__=='__main__':
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result['success'] else 1)

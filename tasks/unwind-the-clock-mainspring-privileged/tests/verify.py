"""Judge the load path, proof interval, face damage and final seat from the 30 Hz record."""
import json
import math
from pathlib import Path
from statistics import median

STAGES = ["load taken", "restrained let-down", "seated transfer", "done"]
# Nominal work-order limits. Allow for the resolution of the witnesses,
# contact readings and first/last recorded poses of a timed hold.
TOL = {"clear_deg": 11.7, "seated_deg": 1.5, "lift_stop_deg": 16.8, "probe_N": 4.,
       "loaded_Nm": .04, "pitch_deg": 15., "pilot_Nm": .10, "end_thrust_N": 18., "tip_N": 8., "stop_N": 9., "median_s": .1,
       "proof_s": 2., "free_motion_deg": 3., "final_s": 1., "still_rad_s": .1}
SEAT_MARGIN_DEG = .25
# Allow a small reading error when crediting a lift to the clear mark.
# The obligation to restrain starts at the marked angle itself.
CLEAR_CREDIT_DEG = TOL["clear_deg"] - .1
CONTACT_NOISE_N = .01
FORCE_MARGIN_N = .05
TORQUE_MARGIN_NM = .0005
FRAME_S = 1 / 30
TIME_ROUNDING_S = .0001


def hands_off_and_still(row):
    for pair, forces in row["contacts"].items():
        bodies = pair.split("|")
        if (any(body.startswith(("robot:", "tool:")) for body in bodies)
                and any(body in ("arbor", "click", "guard", "stand") for body in bodies)
                and forces["N"] > CONTACT_NOISE_N):
            return False
    return all(math.hypot(*part["angvel"]) <= TOL["still_rad_s"]+.005
               for part in row["parts"].values())


def verify(record_dir):
    ep=Path(record_dir)
    audit=json.loads((ep/"audit.json").read_text())
    trace=[json.loads(line) for line in (ep/"trace.jsonl").read_text().splitlines() if line]
    stamps=[None]*4
    first_free=None
    first_unseated=None
    handoff=False
    reverse_under_key=False
    previous=None
    proof_ended=False
    first_clear_turn=None
    proof=[]
    proof_time=None
    proof_range=None
    best_range=None
    max_tip=max_stop=0.
    tip_window=[]
    stop_window=[]
    final_since=None
    measured_pilot=measured_thrust=bool(trace)
    max_pilot=max_thrust=0.
    pilot_window=[]
    thrust_window=[]
    for r in trace:
        t=r["t"]
        angle=r["click_deg"]
        turn=r["turn_deg"]
        at_clear_mark=angle>=TOL["clear_deg"]
        clear=angle>=CLEAR_CREDIT_DEG
        seated=angle<=TOL["seated_deg"]+SEAT_MARGIN_DEG
        loaded=r["spring_Nm"]>TOL["loaded_Nm"]+TORQUE_MARGIN_NM
        load_present=r["spring_Nm"]>=TOL["loaded_Nm"]
        supporting=r["support_Nm"]>0
        square_free=r["square_clear"] and r["square_contact_N"]<=CONTACT_NOISE_N
        tip_window=(tip_window+[r["tip_N"]])[-3:]
        stop_window=(stop_window+[r["tail_N"] if angle>=TOL["lift_stop_deg"] else 0.])[-3:]
        # Earlier records predate the repaired square and cannot certify its loads.
        measured_pilot &= "pilot_Nm" in r
        measured_thrust &= "end_thrust_N" in r
        pilot_window=(pilot_window+[r.get("pilot_Nm",0.)])[-3:]
        thrust_window=(thrust_window+[r.get("end_thrust_N",0.)])[-3:]
        if len(tip_window)==3:
            max_pilot=max(max_pilot,median(pilot_window))
            max_thrust=max(max_thrust,median(thrust_window))
            max_tip=max(max_tip,median(tip_window))
            max_stop=max(max_stop,median(stop_window))
        if at_clear_mark and loaded and not supporting and first_free is None:
            first_free={"t":t,"residual_Nm":r["spring_Nm"],"support_Nm":r["support_Nm"]}
        if at_clear_mark: handoff=True
        if seated: handoff=False
        if loaded and not seated and (square_free or (handoff and not supporting)) and first_unseated is None:
            first_unseated={"t":t,"click_deg":angle}
        if stamps[0] is None:
            off_mark=angle>TOL["seated_deg"]-SEAT_MARGIN_DEG
            if (load_present and supporting and off_mark and r["flank_N"]<=CONTACT_NOISE_N
                    and 0<r["tail_N"]<=TOL["probe_N"]+FORCE_MARGIN_N):
                stamps[0]=t
                if clear:
                    first_clear_turn=turn
        elif stamps[1] is None:
            if clear and supporting:
                if first_clear_turn is None or turn>first_clear_turn:
                    first_clear_turn=turn
                if first_clear_turn-turn>=TOL["pitch_deg"]-.25: stamps[1]=t
            else:
                first_clear_turn=None
        elif stamps[2] is None and load_present and seated and square_free and r["flank_N"]>CONTACT_NOISE_N:
            stamps[2]=t
        if not clear or stamps[2] is None:
            reverse_under_key=False
        elif (previous and previous["click_deg"] >= CLEAR_CREDIT_DEG and supporting
              and not square_free and turn < previous["turn_deg"]):
            reverse_under_key=True
        eligible = stamps[2] is not None and reverse_under_key and clear and square_free
        if eligible and not proof_ended:
            proof.append((t,turn))
        # A change between samples can shorten a valid recorded interval by one frame.
        # For longer free holds, judge only the first two seconds of the attempt.
        if proof and (not eligible or t-proof[0][0]>=TOL["proof_s"]-TIME_ROUNDING_S or r is trace[-1]):
            start = proof[0][0]
            if proof[-1][0]-start >= TOL["proof_s"]-FRAME_S-TIME_ROUNDING_S:
                swings = [a for tick,a in proof if tick-start<=TOL["proof_s"]+TIME_ROUNDING_S]
                span = max(swings)-min(swings)
                best_range=span if best_range is None else min(best_range,span)
                if span<=TOL["free_motion_deg"]+.05 and proof_time is None:
                    proof_time=proof[-1][0]
                    proof_range=span
                proof_ended=True
            proof.clear()
        if not eligible:
            proof_ended=False

        if (proof_time is not None and t>proof_time and not loaded and seated and square_free
                and r["tail_clear"] and hands_off_and_still(r)):
            if final_since is None: final_since=t
        else:
            final_since=None
        previous=r

    last=trace[-1] if trace else {}
    hold=final_since is not None and last["t"]-final_since>=TOL["final_s"]-FRAME_S-TIME_ROUNDING_S
    parts=audit.get("parts",{})
    joints=audit.get("joints_referencing_parts",[])
    required={"ArborBearing","ClickPivot"}
    valid=(set(parts)=={"arbor","click"} and all(p.get("rigid_body_enabled") and not p["gravity_disabled"]
           and not p["kinematic"] for p in parts.values()) and all(j.get("declared") and (
           j.get("kind")=="task_mechanism" or not j.get("enabled")) for j in joints)
           and required.issubset({j["path"].split("/")[-1] for j in joints if j["enabled"]})
           and audit.get("pose_writes_to_parts_after_reset",0)==0)
    preds={"load_taken":{"ok":stamps[0] is not None,"t":stamps[0]},
           "restrained_letdown":{"ok":stamps[1] is not None and first_free is None,"first_unsupported":first_free},
           "seated_transfer":{"ok":stamps[2] is not None and first_unseated is None,"first_unseated_release":first_unseated},
           "free_proof":{"ok":proof_time is not None,"t":proof_time,"range_deg":proof_range,"best_range_deg":best_range},
           "rundown_and_release":{"ok":hold,"residual_Nm":last.get("spring_Nm"),"click_deg":last.get("click_deg")},
           "pilot_intact":{"ok":measured_pilot and max_pilot<=TOL["pilot_Nm"]+TORQUE_MARGIN_NM,
                           "peak_median_Nm":max_pilot if measured_pilot else None},
           "pivot_end_intact":{"ok":measured_thrust and max_thrust<=TOL["end_thrust_N"]+FORCE_MARGIN_N,
                               "peak_median_N":max_thrust if measured_thrust else None},
           "click_undamaged":{"ok":max_stop<=TOL["stop_N"]+FORCE_MARGIN_N,"peak_median_N":max_stop},
           "teeth_undamaged":{"ok":max_tip<=TOL["tip_N"]+FORCE_MARGIN_N,"peak_median_N":max_tip},
           "physics_integrity":{"ok":valid,"joints":joints}}
    success=all(p["ok"] for p in preds.values())
    if success: stamps[-1]=last["t"]
    return {"success":success,"predicates":preds,"tolerances":TOL,
            "stages":[{"name":n,"ok":v is not None,"t":v} for n,v in zip(STAGES,stamps)]}


if __name__=="__main__":
    import sys
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)

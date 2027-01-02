"""Grade the simulator record only. All distances use metres."""

from collections import deque
from pathlib import Path
import math, json
import numpy as np

STAGES = ["vented", "separated", "supported", "keeper latched", "done"]
TOL = dict(hold_s=1.0, linear_m_s=0.005, angular_rad_s=0.15)
POSE_MARGIN = .00025
SAMPLE_S = 1 / 30


def measure(row, home, s):
    parts = row["parts"]
    dest = np.array(s["destination_xy"])

    def pos(n):
        return np.array(parts[n]["pos"])

    def distance(p):
        return np.linalg.norm(p[:2] - dest)

    p = pos("top")
    seat_xy, seat_z = s.get("seat_tolerances", (.012 + POSE_MARGIN, .0025 + POSE_MARGIN))
    support = {
        n
        for pair, c in row["contacts"].items()
        if "top" in pair.split("|") and c["N"] > 0.001
        for n in pair.split("|")
        if n != "top"
    }
    lower = [pos(n) - home[n]["pos"] for n in ["middle", "bottom"]]
    nested = all(
        (
            0.0015 < home[b]["pos"][2] - home[a]["pos"][2] < 0.03
            for a, b in [("bottom", "middle"), ("middle", "top")]
        )
    )
    return (
        p[2] - pos("middle")[2] >= 0.03 - POSE_MARGIN,
        dict(
            rack=support == {"rack"},
            centred=distance(p) <= seat_xy,
            height=abs(p[2] - s["rack_top_z"]) <= seat_z,
        ),
        dict(
            initial_stack=nested,
            lower_lift=max((v[2] for v in lower)) <= 0.005 + POSE_MARGIN,
            lower_shift=max((np.linalg.norm(v[:2]) for v in lower)) <= 0.01 + POSE_MARGIN,
        ),
    )


def rotate(vectors, quat):
    w, *axis = quat / np.linalg.norm(quat)
    cross = np.cross(axis, vectors)
    return vectors + 2 * (w * cross + np.cross(axis, cross))


def bead_in_keeper_frame(row, s, line):
    body = row["parts"]["top"]
    points = rotate(line, np.asarray(body["quat_wxyz"])) + body["pos"]
    pose = row.get("keeper_pose")
    if pose is not None:
        q = np.asarray(pose["quat_wxyz"])
        p = np.asarray(pose["pos"])
        if (p.shape != (3,) or q.shape != (4,) or not np.isfinite(p).all()
                or not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1) > .01):
            raise ValueError("invalid keeper pose")
        return rotate(points - p, q * [1, -1, -1, -1])
    # Older records carry only the prismatic coordinate.
    dx, dy = (points[:, :2] - s["keeper_xy"]).T
    c, sn = math.cos(s["fixture_yaw"]), math.sin(s["fixture_yaw"])
    return np.column_stack((c*dx + sn*dy, c*dy - sn*dx - row["keeper_travel"],
                            points[:, 2] - s["toes"]["top_z"]))


def toe_covers_bead(points, s, xy_margin, z_margin):
    """Clip every marked segment against the space below each physical toe."""
    toe = s["toes"]
    width, depth, thickness = toe["size"]
    delta = np.roll(points, -1, axis=0) - points
    parallel = abs(delta) < 1e-12
    slopes = np.where(parallel, 1., delta)
    for side in (-1, 1):
        y = side * toe["offset"]
        low = [toe["x"] - width/2 - xy_margin, y-depth/2 - xy_margin, s["worktop_z"] - toe["top_z"] - z_margin]
        high = [toe["x"] + width/2 + xy_margin, y+depth/2 + xy_margin, -thickness + z_margin]
        a, b = (low - points) / slopes, (high - points) / slopes
        enters = np.maximum(0., np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1))
        exits = np.minimum(1., np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1))
        misses = (parallel & ((points < low) | (points > high))).any(axis=1)
        if np.any((enters <= exits) & ~misses):
            return True
    return False


def grade(rows, s, audit):
    names = set(s["part_names"])
    joints = audit["joints_referencing_parts"]
    film = "/World/Cell/DishMechanisms/WetFilm"
    physics = (
        set(audit["parts"]) == names
        and audit["pose_writes_to_parts_after_reset"] == 0
        and all(
            (
                v["rigid_body_enabled"] and (not v["kinematic"]) and (not v["gravity_disabled"])
                for v in audit["parts"].values()
            )
        )
        and any(j["path"] == film and j["enabled"] != rows[-1]["film_vented"] for j in joints)
        and all(j["declared"] and (j["path"] == film or not j["enabled"]) for j in joints)
    )
    # Isaac logs every eighth physics step at 240 Hz, rounded to five decimals.
    # A print pauses simulation time. A tool exchange advances it in tool_service.
    # Harbor's no-op has no middle samples at all.
    phases = [row["phase"] for row in rows]
    if (
        len(rows) < 90
        or phases[:30] != ["settle"] * 30
        or phases[-60:] != ["post_finish_hold"] * 60
        or not set(phases[30:-60]) <= {"program", "tool_service"}
    ):
        raise ValueError("expected 1 s settle, optional actions and 2 s final hold")
    for frame, row in enumerate(rows, 1):
        delta = row["t"] - (rows[frame - 2]["t"] if frame > 1 else 0.0)
        if not math.isclose(delta, 1 / 30, abs_tol=0.000011, rel_tol=0):
            raise ValueError(f"missing or mistimed sample at frame {frame}")
        for contact in row["contacts"].values():
            if not math.isfinite(contact["N"]) or contact["N"] < 0:
                raise ValueError("invalid contact force")
    origin = rows[29]["parts"]
    vented = separated = supported = latched = since = None
    line = np.asarray(s["bead_line"])
    undamaged = True
    indexed = returned = opened = False
    windows = {}
    peaks = dict(separator=0., keeper=0., pawl=0., peel=0., end_minus=0., end_plus=0., keeper_floor=0., keeper_lip=0.)

    def bend(element, group, fraction, loaded):
        if not loaded:
            fraction = 0.
        readings = windows.setdefault(element, deque(maxlen=3))
        readings.append(fraction)
        if len(readings) == 3:
            peaks[group] = max(peaks[group], sorted(readings)[1])

    safety = {}
    for row in rows:
        t = row["t"]
        if set(row["parts"]) != names:
            raise ValueError("workpiece missing")
        for v in row["parts"].values():
            if (
                not np.isfinite(v["pos"] + v["quat_wxyz"] + v["linvel"] + v["angvel"]).all()
                or any(
                    len(v[k]) != size
                    for k, size in (("pos", 3), ("quat_wxyz", 4), ("linvel", 3), ("angvel", 3))
                )
                or abs(np.linalg.norm(v["quat_wxyz"]) - 1) > 0.01
            ):
                raise ValueError("invalid pose or velocity")
        if row["phase"] == "settle":
            continue
        lifted, goal, limits = measure(row, origin, s)
        for name, ok in limits.items():
            safety[name] = safety.get(name, True) and bool(ok)
        strokes = row["separator_travel"]
        along = row["keeper_travel"] * s["keeper_hand"]
        if len(strokes) != 3 or not np.isfinite([*strokes, along]).all():
            raise ValueError("missing spring travel")
        loaded_bodies = {
            body.removeprefix("/World/Cell/").split("/", 1)[0]
            for pair, contact in row["contacts"].items() if contact["N"] > .001
            for body in pair.split("|") if body.startswith("/World/Cell/")
        }
        for i, stroke in enumerate(strokes):
            if i != s["vent_sector"]:
                bend(i, "separator", max(0., stroke) / s["leaf_bend"], f"Leaf{i}" in loaded_bodies)
            elif not returned:
                pawl_strain = max(0., stroke - s["index_depth"]) / s["pawl_bend"]
                loaded = f"Leaf{i}" in loaded_bodies
                bend("pawl", "pawl", pawl_strain, loaded)
                indexed = indexed or (loaded and pawl_strain >= .55)
                returned = indexed and stroke <= .0008
            else:
                loaded = f"Leaf{i}" in loaded_bodies
                flex = max(0., stroke - s["peel_throw"]) / s["peel_bend"]
                bend("peel", "peel", flex, loaded)
                opened = opened or (loaded and flex >= .55)
        rises = row["end_rise"]
        if len(rises) != 2 or not np.isfinite(rises).all() or min(rises) < 0:
            raise ValueError("invalid end stem readings")
        for body, group, rise in zip(("EndMinus", "EndPlus"), ("end_minus", "end_plus"), rises):
            bend(group, group, rise / s["end_bend"], body in loaded_bodies)
        if bool(row["pawl_returned"]) != returned or bool(row["film_vented"]) != opened:
            raise ValueError("inconsistent separator return or vent")
        floor, lip = row["keeper_floor_depth"], row["keeper_lip_travel"]
        if not np.isfinite([floor, lip]).all():
            raise ValueError("invalid keeper pocket readings")
        bend("floor", "keeper_floor", max(0., floor - s["pocket_pickup"]) / s["floor_bend"], "KeeperFloor" in loaded_bodies)
        bend("lip", "keeper_lip", abs(lip) / .0016, "KeeperLip" in loaded_bodies)
        end_bend = max(0., -along - .0014, along - s["keeper_throw"] - .0035)
        keeper_loaded = any(
            c["N"] > .001
            and any(n.startswith(("/World/Cell/Keeper/", "/World/Cell/KeeperShoe/",
                                  "/World/Cell/KeeperFloor/", "/World/Cell/KeeperLip/")) for n in pair.split("|"))
            and any(n.startswith(("tool:", "robot:")) or n in names for n in pair.split("|"))
            for pair, c in row["contacts"].items()
        )
        bend("keeper", "keeper", end_bend / s["keeper_bend"], keeper_loaded)
        undamaged = undamaged and not row["damage"] and max(peaks.values()) < 1.
        if vented is None and row["film_vented"]:
            vented = t
        if vented is not None and separated is None and lifted:
            separated = t
        if separated is not None and supported is None and all(goal.values()):
            supported = t
        parked = (row["keeper_caught"] and
                  abs(row["keeper_travel"] - s["keeper_hand"] * (s["keeper_throw"] + .0035)) <= .0015 + POSE_MARGIN)
        retained = parked and toe_covers_bead(bead_in_keeper_frame(row, s, line), s,
                                              s.get("bead_ink_half_width", .0006), POSE_MARGIN)
        if supported is not None and latched is None and retained and all(goal.values()):
            latched = t
        free = row["attached"] is None and (
            not any(
                (
                    any((n.startswith(("tool:", "robot:")) for n in pair.split("|")))
                    and (names.intersection(pair.split("|")) or any(
                        n.startswith(("/World/Cell/Keeper", "/World/Cell/Leaf", "/World/Cell/End")) for n in pair.split("|")
                    ))
                    for pair, c in row["contacts"].items()
                    if c["N"] > 0.001
                )
            )
        )
        still = all(
            (
                np.linalg.norm(row["parts"][n]["linvel"]) <= TOL["linear_m_s"] * 1.02
                and np.linalg.norm(row["parts"][n]["angvel"]) <= TOL["angular_rad_s"] * 1.02
                for n in names
            )
        )
        if latched is not None and retained and all(goal.values()) and free and still and not row["vacuum"]:
            if since is None:
                since = t
        else:
            since = None
    # Each contact and velocity row describes the interval ending at its timestamp.
    stable = 0.0 if since is None else t - since + SAMPLE_S
    flags = dict(
        physics_integrity=physics,
        complete_trace=True,
        film_vented=vented is not None,
        top_separated=separated is not None,
        keeper_parked=parked,
        toe_over_bead=retained,
        flexures_intact=undamaged,
        **goal,
        **safety,
        released_stable=stable >= TOL["hold_s"] - .000011,
    )
    preds = {name: {"ok": bool(v)} for name, v in flags.items()}
    # Record the unpadded gap so a failed placement can be diagnosed from its verdict.
    points = bead_in_keeper_frame(rows[-1], s, line)
    lo, hi = 0., float(np.max(abs(points))) + sum(s["toes"]["size"]) + s["toes"]["offset"]
    for _ in range(24):
        mid = (lo + hi) / 2
        if toe_covers_bead(points, s, mid, mid):
            hi = mid
        else:
            lo = mid
    preds["toe_over_bead"]["centreline_gap_mm_max_axis"] = round(1000 * hi, 3)
    preds["released_stable"]["seconds"] = stable
    preds["flexures_intact"]["peak_median_fraction"] = peaks
    success = all((v["ok"] for v in preds.values()))
    return dict(
        success=success,
        predicates=preds,
        tolerances=TOL,
        stages=[
            dict(name=name, ok=at is not None, t=at)
            for name, at in zip(STAGES, [vented, separated, supported, latched, t if success else None])
        ],
    )


def verify(record_dir):
    d = Path(record_dir)
    try:
        return grade(
            [json.loads(line) for line in (d / "trace.jsonl").read_text().splitlines() if line.strip()],
            json.loads((d / "scene_spec.json").read_text()),
            json.loads((d / "audit.json").read_text()),
        )
    except (OSError, AttributeError, ValueError, IndexError, TypeError, KeyError, ArithmeticError) as exc:
        return dict(
            success=False,
            predicates={"complete_trace": {"ok": False, "reason": str(exc)}},
            stages=[dict(name=n, ok=False, t=None) for n in STAGES],
            tolerances=TOL,
        )


if __name__ == "__main__":
    import sys

    result = verify(sys.argv[1])
    print(json.dumps(result, indent=1))
    sys.exit(0 if result["success"] else 1)

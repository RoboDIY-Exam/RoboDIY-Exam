#!/usr/bin/env python3
"""Verifier of <task>: judges the recorded live episode from its files, with no learned judge and nothing the agent
wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir).

Record files (written by the robot service, docs/task-format.md): scene_spec.json, trace.jsonl (one row every 1/30 s:
robot, tool, every part's pose and velocity, contacts), events.json, audit.json, api_calls.jsonl, final.json.

verify() returns:
  success     True only if every predicate holds
  predicates  {name: {"ok": bool, ...measured values}}; the thresholds equal those in instruction.md
  stages      [{"name", "ok", "t"}, ...] in order; a stage is done when its condition first holds after the stage
              before it (judged over the whole trace, since later steps may undo an earlier one)
A predicate on the final state must also require that the robot has released the parts and they are still.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json, sys
from pathlib import Path

TOL = {}          # every threshold, in one place, the same numbers as instruction.md


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    preds, stages = {}, []
    raise NotImplementedError("write the task's predicates and stages")
    return {"success": all(p["ok"] for p in preds.values()), "predicates": preds, "stages": stages, "tolerances": TOL}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)

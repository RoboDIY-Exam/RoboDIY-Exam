"""The robot API: what a request to the robot service does (the client in the agent's kit has the same methods). Units:
metres, seconds, degrees. World frame Z up.

The robot is a Franka Panda with a fixed base. Motions are bounded: TCP inside the workspace box, speed
<= 0.25 m/s, joint moves within limits. The TCP is the working point of the CURRENT tool (see
inspect_tools()["tcp_below_flange_m"]); move_hand keeps the tool axis vertical (pointing down) unless
tilt_deg is given. Tool changes happen only through request_tool(), which drives the hand into the
black-box tool station (assumed tool service) and back out.
"""
from __future__ import annotations
import json, math, time
import numpy as np
from robodiy_sim import env as E
from robodiy_sim import author as S

MAX_SPEED = 0.25


class EpisodeOver(Exception):
    pass


class RobotAPI:
    def __init__(self, env, inventory_public, privileged=True, sim_budget_s=900.0, call_log=None, open_set=False, designs=None):
        self._env = env; self._inv = inventory_public; self._priv = privileged
        self._open = open_set; self._designs = designs or {}
        self._budget = sim_budget_s; self._calls = call_log if call_log is not None else []
        self._finished = False

    # ---------------------------------------------------------------- helpers
    def _log(self, name, args, result):
        self._calls.append({"t": round(float(self._env.world.current_time), 4), "call": name, "args": args, "result": result})
        return result

    def _check(self):
        if self._finished:
            raise EpisodeOver("finish() was already called")
        if self._env.clock() > self._budget:
            raise EpisodeOver(f"simulated-time budget of {self._budget:.0f} s exhausted")

    # ---------------------------------------------------------------- API
    def observe(self):
        """Robot and tool state: time_s (the episode clock), tool, prints_used/prints_max, tcp_xyz, hand_flange_xyz,
        hand_quat_wxyz, joints_rad, jaw_opening_m, vacuum_on, vacuum_holding, and wrist_wrench: the force that what the
        hand, the fingers and the tool touch exerts on them (N, world frame; pressing down on something reads +z), and its
        torque about the wrist flange (N m), averaged over the last 1/30 s, with sensor noise (about 0.3 N, 0.03 N m), not
        counting the tool's own weight. In the privileged mode it also reports the exact poses and sizes of the objects
        and fixtures (objects, fixtures)."""
        self._check(); env = self._env
        hp, hq = env.hand_pose()
        o = {"time_s": round(env.clock(), 3), "tool": env.tool, "prints_used": len(env.prints_done), "prints_max": env.max_prints,
             "tcp_xyz": env.tcp().round(5).tolist(), "hand_flange_xyz": hp.round(5).tolist(), "hand_quat_wxyz": hq.round(5).tolist(),
             "joints_rad": np.asarray(env.robot.get_joint_positions(), float)[:7].round(5).tolist(),
             "jaw_opening_m": env.jaw_opening(), "vacuum_on": env.vacuum, "vacuum_holding": env.attached,
             "recent_contacts": {k: v for k, v in sorted(((k, round(v["force_max_N"], 2)) for k, v in env.contact_tick.items()), key=lambda kv: -kv[1])[:12]}}
        if self._priv:
            o.update(env.task.privileged_observation(env))
        return self._log("observe", {}, o)

    def inspect_tools(self):
        """Tool library (IDs + public metadata), current tool, per-tool TCP offset; in the open-set task also your
        submitted designs ("D:<name>") with the printer's verdict and properties."""
        if self._open:
            r = {"current_tool": self._env.tool, "tools": self._inv, "designs": {k: v["public"] for k, v in self._designs.items()},
                 "tcp_below_flange_m": {"T00": S.TOOLS_PUBLIC_TCP["T00"], **{"D:" + k: S.TOOLS_PUBLIC_TCP[v["tid"]] for k, v in self._designs.items() if v["tid"] in S.TOOLS_PUBLIC_TCP}},
                 "prints_used": len(self._env.prints_done), "prints_max": self._env.max_prints, "print_time_charged_s": self._env.print_time_s}
        else:
            ids = {t.get("id") for t in self._inv}
            r = {"current_tool": self._env.tool, "tools": self._inv,
                 "tcp_below_flange_m": {k: v for k, v in S.TOOLS_PUBLIC_TCP.items() if k in ids}}
            if self._designs:
                r["designs"] = {k: v["public"] for k, v in self._designs.items()}
                r["tcp_below_flange_m"].update({"D:" + k: S.TOOLS_PUBLIC_TCP[v["tid"]] for k, v in self._designs.items() if v["tid"] in S.TOOLS_PUBLIC_TCP})
                r["prints_used"] = len(self._env.prints_done); r["prints_max"] = self._env.max_prints; r["print_time_charged_s"] = self._env.print_time_s
        return self._log("inspect_tools", {}, {"current_tool": r["current_tool"]}) and r

    def request_tool(self, tool_id):
        """Drive to the black-box station, insert the hand, dwell, withdraw with tool `tool_id` mounted.
        tool_id: a tool ID from inspect_tools() (open-set tasks: only "T00"), or "D:<name>" for your design designs/<name>/ (printed
        on its first request: +60 s on the episode clock, at most 3 prints per episode). Release any held part first
        (open jaws / vacuum off). Takes about 15 s of simulated time plus any print time."""
        self._check()
        tid = str(tool_id)
        if tid.startswith("D:") or tid.startswith("design:"):          # printed designs (open set, or closed set + printer)
            name = tid.split(":", 1)[1]
            dsg = self._designs.get(name)
            if dsg is None:
                return self._log("request_tool", {"tool_id": tool_id}, {"ok": False, "reason": f"no design named {name!r} was submitted (designs/{name}/)"})
            if not dsg["public"]["printable"]:
                return self._log("request_tool", {"tool_id": tool_id}, {"ok": False, "reason": "design failed the printer checks: " + "; ".join(dsg["public"]["failed_checks"])})
            tid = dsg["tid"]
        elif self._open and tid != "T00":
            return self._log("request_tool", {"tool_id": tool_id}, {"ok": False, "reason": "unknown tool id: this task offers the stock fingers T00 and your own printed designs 'D:<name>'"})
        elif not self._open and tid not in {t.get("id") for t in self._inv}:
            return self._log("request_tool", {"tool_id": tool_id}, {"ok": False, "reason": f"unknown tool id {tid!r}: see inspect_tools()"})
        r = self._env.tool_service(tid)
        return self._log("request_tool", {"tool_id": tool_id}, r)

    def move_hand(self, x, y, z, yaw_deg=0.0, tilt_deg=0.0, speed=0.10, stop_on_contact_N=None):
        """Straight-line move of the current tool's TCP to (x,y,z). yaw_deg rotates the hand about the
        vertical (0: jaws close along world y; 90: along world x). tilt_deg tilts the tool axis away from
        vertical (about the hand's jaw axis), |tilt| <= 75. speed in m/s, 0.01 to 0.25 (a lower value is raised
        to 0.01). stop_on_contact_N: a guarded move that stops as soon as the tool touches anything with more than
        this force; while the tool holds a part (gripped or on the vacuum cup), it is that part's contact with
        everything else that counts. A guarded move also stops when the arm cannot follow (something blocks it).
        Returns reached / error_mm, or stopped_on_contact with stopped_by ("force" or "tracking_lag"),
        contact_force_N (the force that stopped it) and remaining_mm. The arm is position-controlled and
        compliant: a step of a fraction of a millimetre into a stiff contact pushes only a few newtons, and a
        sideways load moves the hand by a millimetre or more."""
        self._check()
        args = {"x": x, "y": y, "z": z, "yaw_deg": yaw_deg, "tilt_deg": tilt_deg, "speed": speed, "stop_on_contact_N": stop_on_contact_N}
        for k, (lo, hi) in self._env.task.workspace(self._env.spec).items():
            if not lo <= float(args[k]) <= hi:
                return self._log("move_hand", args, {"reached": False, "reason": f"{k}={args[k]:.3f} outside workspace {lo:.3f}..{hi:.3f}"})
        head = float(getattr(self._env, "base_yaw", 0.0))               # the robot's heading (0 unless a house turns it)
        if abs(float(tilt_deg)) > 75 or abs((float(yaw_deg) - head + 180.0) % 360.0 - 180.0) > 170:
            return self._log("move_hand", args, {"reached": False, "reason": "yaw/tilt out of range" + (
                f" (yaw within 170 deg of the robot's heading, {head:.0f} deg)" if head else "")})
        speed = min(max(float(speed), 0.01), MAX_SPEED)
        sf = None if stop_on_contact_N is None else max(1.0, float(stop_on_contact_N))
        r = self._env.move_tcp([float(x), float(y), float(z)], float(yaw_deg), float(tilt_deg), speed, stop_force=sf)
        r["tcp_xyz"] = self._env.tcp().round(5).tolist()
        return self._log("move_hand", args, r)

    def move_joints(self, q, duration=2.0):
        """Joint-space move of the 7 arm joints (rad), linear interpolation over `duration` (>= max|dq|/1.0 s)."""
        self._check(); env = self._env
        q = np.asarray(q, float)[:7]
        lim = np.asarray(env.robot._articulation_view.get_dof_limits())[0][:7]
        if np.any(q < lim[:, 0]) or np.any(q > lim[:, 1]):
            return self._log("move_joints", {"q": q.tolist()}, {"ok": False, "reason": "outside joint limits"})
        q0 = env.cmd[:7].copy(); duration = max(float(duration), float(np.max(np.abs(q - q0))) / 1.0, 0.2)
        n = max(1, int(round(duration * 30)))
        for j in range(n):
            u = (j + 1) / n; u = u * u * (3 - 2 * u)
            env.chunk_to(np.concatenate([q0 + (q - q0) * u, env.cmd[7:]]))
        env.settle(0.6)
        return self._log("move_joints", {"q": q.round(4).tolist(), "duration": duration}, {"ok": True, "tcp_xyz": env.tcp().round(5).tolist()})

    def set_jaws(self, opening_m):
        """Finger tools only: command the jaw opening (distance between the gripping faces, m). The drive
        force is capped at the tool's grip-force limit, so closing on a part squeezes it at that limit."""
        self._check()
        return self._log("set_jaws", {"opening_m": opening_m}, self._env.set_jaw(float(opening_m)))

    def set_vacuum(self, on):
        """Suction tool only: vacuum on/off. A part is held only if the measured seal check passes."""
        self._check()
        return self._log("set_vacuum", {"on": bool(on)}, self._env.set_vacuum(bool(on)))

    def wait(self, seconds):
        """Let the simulation run for `seconds` (at most 10 s per call), holding the last commanded targets."""
        self._check(); s = min(max(float(seconds), 0.0), 10.0)
        self._env.hold(s)
        return self._log("wait", {"seconds": s}, {"ok": True})

    def snapshot(self, tag="snap"):
        """Render the overview + close-up cameras to image files (only when a renderer is active)."""
        self._check()
        f = getattr(self._env, "snapshot_fn", None)
        r = f(str(tag)) if f else {"images": [], "note": "no renderer in this run"}
        return self._log("snapshot", {"tag": tag}, r)

    def caption(self, text, focus_xyz=None, closeup=True):
        """Set the one-line caption of this episode's video, naming the current step in a few words ("Press head: press
        the outer ring until the bearing seats"), and where the close-up camera looks. It has no effect on the robot or
        the scene; reference solutions use it to label their steps."""
        self._check(); env = self._env
        env.caption = str(text)[:90]; env.show_pip = bool(closeup)
        env.focus = None if focus_xyz is None else np.asarray(focus_xyz, float)
        return self._log("caption", {"text": env.caption}, {"ok": True})

    def finish(self):
        """End the episode. The runner then holds the robot still for 2 s and grades the final state."""
        self._finished = True
        return self._log("finish", {}, {"ok": True, "time_s": round(self._env.clock(), 3)})

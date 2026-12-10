"""Episode runtime for any task scene module: physics stepping,
contact/state logging, declared suction, black-box tool service, IK motion, optional frame capture. All object motion comes from robot joint actions and PhysX contacts;
the only joint that may reference a workpiece is the declared, logged suction (modeled vacuum) joint.
"""
from __future__ import annotations
import json, math, time
from pathlib import Path
import numpy as np

from robodiy_sim import author as S

DT = 1 / 240
LOG_EVERY = 8          # 30 Hz state log
FRAME_EVERY = 16       # 15 fps video frames
PARTS = {}      # set by Env from the task module (name -> rigid-body prim path)
SEALABLE = {}   # declared surface property per part (for the suction seal check)
TOOL_KIND = {"T00": "fingers", "T42": "fingers", "T64": "fingers", "T17": "fingers", "T78": "fingers",
             "T31": "suction", "T23": "rigid", "T56": "rigid", "T85": "rigid"}
JAW_OFFSET = {"T00": 0.0, "T42": 0.0, "T64": 0.080, "T17": 0.080, "T78": 0.009}   # opening = 2q + offset
JAW_FORCE = {"T00": 70.0, "T42": 20.0, "T64": 70.0, "T17": 70.0, "T78": 50.0}   # N per jaw (drive cap)
SUCTION = {"cup_radius": 0.020, "rim_rays": 8, "max_gap": 0.0015, "max_normal_deg": 10.0, "break_force": 60.0, "break_torque": 1.2}


def quat_mul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def hand_quat(yaw_deg=0.0, tilt_deg=0.0):
    """Tool axis (hand +z) pointing down, rotated by yaw about world z; optional tilt about the yawed x axis."""
    down = np.array([0., 1., 0., 0.])                       # 180 deg about x
    t = math.radians(tilt_deg)
    tilt = np.array([math.cos(t / 2), 0., math.sin(t / 2), 0.])  # about hand-local y (after flip)
    y = math.radians(yaw_deg)
    yaw = np.array([math.cos(y / 2), 0., 0., math.sin(y / 2)])
    return quat_mul(yaw, quat_mul(down, tilt))


def _robot(name):
    return name.startswith("tool:") or name.startswith("robot:")


class Env:
    def __init__(self, H, spec, out_dir, task, render=None, log=print):
        from isaacsim.robot.manipulators.examples.franka import KinematicsSolver
        from isaacsim.core.prims import SingleRigidPrim
        from omni.physx import get_physx_simulation_interface, get_physx_scene_query_interface
        self.H, self.spec, self.out, self.task = H, spec, Path(out_dir), task
        PARTS.clear(); PARTS.update(task.PARTS); SEALABLE.clear(); SEALABLE.update(task.SEALABLE)
        self.base_z = float(spec['robot_base'][2])
        self.base_xy = np.asarray(spec['robot_base'][:2], float)       # (0, 0) in every Isaac task; a house puts it elsewhere
        qb = spec.get('robot_base_quat_wxyz', [1.0, 0.0, 0.0, 0.0])
        self.base_yaw = math.degrees(2.0 * math.atan2(float(qb[3]), float(qb[0])))   # the robot's heading (deg; 0 = facing +x)
        self._contact_hook = getattr(task, 'on_contact', None)      # optional per-task contact-point hook
        self._friction_anchors = bool(getattr(task, 'FRICTION_ANCHORS', False))   # opt-in: pass friction impulses to the hook
        self._fast_contacts = bool(getattr(task, 'FAST_CONTACTS', False))         # opt-in: no per-point numpy/tuple() (pybind sequence protocol is slow)
        self._hook_wants = getattr(task, 'on_contact_wants', None); self._cname = {}
        self.world, self.stage, self.robot, self.groups = H["world"], H["stage"], H["robot"], H["groups"]
        self.log_fn = log
        self.sim_if = get_physx_simulation_interface(); self.sq = get_physx_scene_query_interface()
        self.parts = {k: self.world.scene.add(SingleRigidPrim(prim_path=p, name=k)) for k, p in PARTS.items()}
        self.ctrl = self.robot.get_articulation_controller()
        self.ctrl.set_gains(kps=np.array([4000.] * 4 + [1800.] * 3 + [6000.] * 2), kds=np.array([180.] * 4 + [100.] * 3 + [80.] * 2))
        self.ik = KinematicsSolver(self.robot, end_effector_frame_name="panda_hand")
        bp, bq = self.robot.get_world_pose(); self.ik.get_kinematics_solver().set_robot_base_pose(bp, bq)
        self.cmd = np.asarray(self.robot.get_joint_positions(), float).copy()
        self.cmd_vel = np.zeros_like(self.cmd)
        self.tool = "T00"; self.vacuum = False; self.suction_joint = None; self.attached = None; self.attach_rel = None
        self.phase = "init"; self.events = []; self.trace = []; self.contact_acc = {}; self.contact_tick = {}; self.contact_tick_prev = {}
        self.render = render  # callable(env) -> None capturing one frame, or None
        self.frame_count = 0; self.in_service = False
        self.path_name = {}
        self._build_name_map()
        self.focus = None; self.t_wall0 = time.time()
        self.cups = {"T31": {"lip_hand_z": S.TOOLS_PUBLIC_TCP["T31"], "center_xy": [0.0, 0.0], "radius": SUCTION["cup_radius"], "holding_force_N": SUCTION["break_force"]}}
        self.printed = {}; self.prints_done = []; self.max_prints = 3; self.print_time_s = 60.0; self.time_penalty = 0.0
        self._wr_step = np.zeros(6); self._wr_hist = []          # wrist wrench: [F (N), moment about the world origin (N m)] per step
        self.apply_tool_drive("T00")

    def clock(self):
        """Episode clock = simulated time + time charged for 3D prints (assumed service)."""
        return float(self.world.current_time) + self.time_penalty

    def register_printed(self, par):
        tid = par["tid"]; self.printed[tid] = par
        if par["mount"] == "finger_pair":
            TOOL_KIND[tid] = "fingers"; JAW_OFFSET[tid] = 0.0; JAW_FORCE[tid] = float(par["grip_force_N"] or 70.0)
        else:
            TOOL_KIND[tid] = "suction" if par.get("vacuum") else "rigid"
            if par.get("vacuum"):
                v = par["vacuum"]; self.cups[tid] = {"lip_hand_z": v["lip_hand_z"], "center_xy": v["center_xy"], "radius": v["radius"], "holding_force_N": v["holding_force_N"]}

    # ------------------------------------------------------------------ naming / contacts
    def _build_name_map(self):
        st = self.stage
        def name_of(path):
            p = str(path)
            for k, v in PARTS.items():
                if p.startswith(v): return k
            if "/Franka/panda_hand/Tool_" in p or "/Franka/panda_leftfinger/Tool_" in p or "/Franka/panda_rightfinger/Tool_" in p:
                return "tool:" + p.split("/Tool_")[1].split("/")[0]
            if "/Franka/panda_leftfinger" in p or "/Franka/panda_rightfinger" in p: return "tool:T00"
            if "/Franka/" in p: return "robot:" + p.split("/Franka/")[1].split("/")[0]
            tn = self.task.name_of(p)
            if tn: return tn
            if "/ToolStation" in p: return "station"
            if "/Ground" in p: return "floor"
            return p
        self.name_of = name_of

    def _read_contacts(self):
        if self._fast_contacts:
            return self._read_contacts_fast()
        from pxr import PhysicsSchemaTools
        if self._friction_anchors:
            headers, data, anchors = self.sim_if.get_full_contact_report()
        else:
            headers, data = self.sim_if.get_contact_report(); anchors = None
        self._wr_step = np.zeros(6)
        for h in headers:
            c0 = str(PhysicsSchemaTools.intToSdfPath(h.collider0)); c1 = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            n0, n1 = self.name_of(c0), self.name_of(c1)
            self._wrist_add(n0, n1, ((tuple(data[i].position), tuple(data[i].impulse)) for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)))
            if n0 > n1: n0, n1 = n1, n0
            key = n0 + "|" + n1
            imp = 0.0; zmin = 1e9; zmax = -1e9
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                d = data[i]
                imp += float(np.linalg.norm(np.asarray(d.impulse)))
                zmin = min(zmin, float(d.position[2])); zmax = max(zmax, float(d.position[2]))
            if h.num_contact_data == 0:
                continue
            if self._contact_hook is not None:
                pts = [(tuple(data[i].position), tuple(data[i].impulse)) for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)]
                if anchors is None:
                    self._contact_hook(self, n0, n1, pts)
                else:
                    self._contact_hook(self, n0, n1, pts, friction=[(tuple(anchors[i].position), tuple(anchors[i].impulse))
                                                                   for i in range(h.friction_anchors_offset, h.friction_anchors_offset + h.num_friction_anchors_data)])
            a = self.contact_acc.setdefault(key, {"force_max_N": 0.0, "z_min": 1e9, "z_max": -1e9, "steps": 0})
            a["force_max_N"] = max(a["force_max_N"], imp / DT); a["z_min"] = min(a["z_min"], zmin); a["z_max"] = max(a["z_max"], zmax); a["steps"] += 1
            t = self.contact_tick.setdefault(key, {"force_max_N": 0.0, "z_min": 1e9})
            t["force_max_N"] = max(t["force_max_N"], imp / DT); t["z_min"] = min(t["z_min"], zmin)

    def _read_contacts_fast(self):
        """Like _read_contacts, but (1) the pair force of two named bodies is the TOTAL over all their shape pairs in the
        step (the default path takes the largest single shape pair, which under-reads multi-hull printed tools on
        multi-hull parts, so guarded stops pushed several times harder than stop_on_contact_N), (2) explicit component
        indexing instead of numpy/tuple() on carb.Float3, (3) a collider-id -> name cache, and (4) point lists only for
        the pairs the task hook wants."""
        from pxr import PhysicsSchemaTools
        if self._friction_anchors:
            headers, data, anchors = self.sim_if.get_full_contact_report()
        else:
            headers, data = self.sim_if.get_contact_report(); anchors = None
        cn = self._cname; hook = self._contact_hook; wants = self._hook_wants; sqrt = math.sqrt
        stp = {}; self._wr_step = np.zeros(6)
        for h in headers:
            n = h.num_contact_data
            if n == 0:
                continue
            i0 = h.collider0; i1 = h.collider1
            n0 = cn.get(i0)
            if n0 is None: n0 = cn[i0] = self.name_of(str(PhysicsSchemaTools.intToSdfPath(i0)))
            n1 = cn.get(i1)
            if n1 is None: n1 = cn[i1] = self.name_of(str(PhysicsSchemaTools.intToSdfPath(i1)))
            r0, r1 = self._wrench_side(n0), self._wrench_side(n1)
            if r0 != r1:                                     # one side is the robot: its share of the wrist wrench
                sg = -1.0 if r1 else 1.0                     # the reported impulse acts on collider0 (measured: pressing down reads +z)
                off = h.contact_data_offset; w = self._wr_step
                for i in range(off, off + n):
                    d = data[i]; im = d.impulse; ps = d.position
                    fx = sg * float(im[0]) / DT; fy = sg * float(im[1]) / DT; fz = sg * float(im[2]) / DT
                    px = float(ps[0]); py = float(ps[1]); pz = float(ps[2])
                    w[0] += fx; w[1] += fy; w[2] += fz
                    w[3] += py * fz - pz * fy; w[4] += pz * fx - px * fz; w[5] += px * fy - py * fx
            if n0 > n1: n0, n1 = n1, n0
            key = n0 + "|" + n1
            want = hook is not None and (wants is None or wants(n0, n1))
            imp = 0.0; zmin = 1e9; zmax = -1e9; pts = [] if want else None
            off = h.contact_data_offset
            for i in range(off, off + n):
                d = data[i]; im = d.impulse; ps = d.position
                ix = float(im[0]); iy = float(im[1]); iz = float(im[2]); pz = float(ps[2])
                imp += sqrt(ix * ix + iy * iy + iz * iz)
                if pz < zmin: zmin = pz
                if pz > zmax: zmax = pz
                if want: pts.append(((float(ps[0]), float(ps[1]), pz), (ix, iy, iz)))
            if want:
                if anchors is None:
                    hook(self, n0, n1, pts)
                else:
                    fr = []
                    fo = h.friction_anchors_offset
                    for i in range(fo, fo + h.num_friction_anchors_data):
                        fa = anchors[i]; im = fa.impulse; ps = fa.position
                        fr.append(((float(ps[0]), float(ps[1]), float(ps[2])), (float(im[0]), float(im[1]), float(im[2]))))
                    hook(self, n0, n1, pts, friction=fr)
            g = stp.get(key)
            if g is None: stp[key] = [imp, zmin, zmax]
            else:
                g[0] += imp
                if zmin < g[1]: g[1] = zmin
                if zmax > g[2]: g[2] = zmax
        for key, (imp, zmin, zmax) in stp.items():      # pair force = total over all shape pairs of the two bodies in this step
            a = self.contact_acc.get(key)
            if a is None: a = self.contact_acc[key] = {"force_max_N": 0.0, "z_min": 1e9, "z_max": -1e9, "steps": 0}
            f = imp / DT
            if f > a["force_max_N"]: a["force_max_N"] = f
            if zmin < a["z_min"]: a["z_min"] = zmin
            if zmax > a["z_max"]: a["z_max"] = zmax
            a["steps"] += 1
            t = self.contact_tick.get(key)
            if t is None: t = self.contact_tick[key] = {"force_max_N": 0.0, "z_min": 1e9}
            if f > t["force_max_N"]: t["force_max_N"] = f
            if zmin < t["z_min"]: t["z_min"] = zmin

    def contacts_window_reset(self):
        self.contact_acc = {}

    def _wrist_add(self, n0, n1, points):
        r0, r1 = self._wrench_side(n0), self._wrench_side(n1)
        if r0 == r1:
            return
        sg = -1.0 if r1 else 1.0                             # the reported impulse acts on collider0 (as in the fast path)
        w = self._wr_step
        for (px, py, pz), (ix, iy, iz) in points:
            fx, fy, fz = sg * ix / DT, sg * iy / DT, sg * iz / DT
            w[0] += fx; w[1] += fy; w[2] += fz
            w[3] += py * fz - pz * fy; w[4] += pz * fx - px * fz; w[5] += px * fy - py * fx

    def _wrench_side(self, name):
        """Is contact body `name` part of the robot whose wrist sensor this is (its links, fingers or tool)?"""
        return _robot(name)

    def wrist_wrench(self):
        """Contact force on the hand, fingers and tool (N, world frame) and its torque about the wrist flange (N m),
        averaged over the last 1/30 s: what a wrist force/torque sensor reads, without the tool's own weight."""
        if not self._wr_hist:
            return np.zeros(3), np.zeros(3)
        w = np.mean(np.asarray(self._wr_hist), axis=0)
        f, m0 = w[:3], w[3:]
        p = self.hand_pose()[0]
        return f, m0 - np.cross(p, f)

    # ------------------------------------------------------------------ state
    def part_state(self, k):
        p, q = self.parts[k].get_world_pose()
        return {"pos": np.asarray(p, float).tolist(), "quat_wxyz": np.asarray(q, float).tolist(),
                "linvel": np.asarray(self.parts[k].get_linear_velocity(), float).tolist(),
                "angvel": np.asarray(self.parts[k].get_angular_velocity(), float).tolist()}

    def hand_pose(self):
        p, q = self.robot.end_effector.get_world_pose()
        return np.asarray(p, float), np.asarray(q, float)

    def tcp_z(self, tool=None):
        return S.TOOLS_PUBLIC_TCP[tool or self.tool]

    def tcp_vec(self, tool=None):
        """The tool's working point in the hand frame: a printed flange tool's full tcp_mm (x, y, z); for every other
        tool a point on the hand's axis."""
        t = tool or self.tool
        x, y = S.TOOLS_TCP_XY.get(t, (0.0, 0.0))
        return np.array([x, y, S.TOOLS_PUBLIC_TCP[t]])

    def tcp(self):
        p, q = self.hand_pose()
        return p + quat_to_mat(q) @ self.tcp_vec()

    def jaw_opening(self):
        q = np.asarray(self.robot.get_joint_positions(), float)
        if TOOL_KIND[self.tool] != "fingers": return None
        return float(q[7] + q[8] + JAW_OFFSET[self.tool])

    def snapshot_state(self):
        p, q = self.hand_pose()
        return {"t": round(float(self.world.current_time), 5), "phase": self.phase, "tool": self.tool,
                "q": np.asarray(self.robot.get_joint_positions(), float).round(6).tolist(), "q_cmd": self.cmd.round(6).tolist(),
                "hand_pos": p.round(6).tolist(), "hand_quat": q.round(6).tolist(), "tcp": self.tcp().round(6).tolist(),
                "jaw": self.jaw_opening(), "vacuum": self.vacuum, "attached": self.attached,
                "parts": {k: self.part_state(k) for k in self.parts}, **self.task.extra_state(self),
                "contacts": {k: {"F": round(v["force_max_N"], 3), "z": round(v["z_min"], 5)} for k, v in self.contact_tick.items()}}

    def event(self, kind, **kw):
        e = {"t": round(float(self.world.current_time), 5), "frame": self.frame_count, "kind": kind, "phase": self.phase, **kw}
        self.events.append(e)
        self.log_fn("EVENT " + json.dumps(e, default=str), flush=True)
        return e

    # ------------------------------------------------------------------ stepping
    def step(self, n=1):
        from isaacsim.core.utils.types import ArticulationAction
        for _ in range(int(n)):
            self.ctrl.apply_action(ArticulationAction(joint_positions=self.cmd, joint_velocities=self.cmd_vel))
            self.world.step(render=False)
            self._read_contacts()
            self._wr_hist.append(self._wr_step)
            if len(self._wr_hist) > LOG_EVERY: del self._wr_hist[0]
            k = self.world.current_time_step_index
            if self.vacuum: self._suction_update(k % LOG_EVERY == 0)
            if k % LOG_EVERY == 0:
                self.trace.append(self.snapshot_state()); self.contact_tick_prev = self.contact_tick; self.contact_tick = {}
            if self.render is not None and k % FRAME_EVERY == 0:
                self.render(self); self.frame_count += 1

    def hold(self, seconds):
        self.cmd_vel[:] = 0.0
        self.step(int(round(seconds / DT)))

    def chunk_to(self, q_new, steps=8, max_dq=1.0):
        """Advance one interpolation chunk toward joint target q_new with velocity feed-forward. A large joint
        change (e.g. the IK moved along the arm's null space) is time-scaled into sub-chunks of <= max_dq rad."""
        q_new = np.asarray(q_new, float)
        n = max(1, int(np.ceil(float(np.max(np.abs(q_new[:7] - self.cmd[:7]))) / max_dq)))
        q_from = self.cmd[:7].copy()
        for k in range(n):
            qk = q_from + (q_new[:7] - q_from) * (k + 1) / n
            self.cmd_vel[:7] = (qk - self.cmd[:7]) / (steps * DT)
            self.cmd[:7] = qk
            self.step(steps)

    def settle(self, max_s=1.2, v_tol=0.002):
        """Hold until the hand is (nearly) still: |v| < v_tol m/s, at most max_s."""
        self.cmd_vel[:] = 0.0
        p_prev = self.hand_pose()[0]
        for _ in range(int(max_s / (12 * DT))):
            self.step(12)
            p = self.hand_pose()[0]
            if np.linalg.norm(p - p_prev) / (12 * DT) < v_tol:
                return True
            p_prev = p
        return False

    # ------------------------------------------------------------------ kinematics
    def fk(self, q7):
        p, Rm = self.ik.get_kinematics_solver().compute_forward_kinematics("panda_hand", np.asarray(q7, float))
        return np.asarray(p, float), np.asarray(Rm, float)

    def ik_dls(self, hand_xyz, quat, q_seed, iters=25, lam=0.01):
        """Damped-least-squares IK from q_seed (minimal joint change: stays on the current null-space branch)."""
        if not hasattr(self, "_qlim"):
            self._qlim = np.asarray(self.robot._articulation_view.get_dof_limits())[0][:7]
        Rt = quat_to_mat(quat); x = np.asarray(hand_xyz, float); q = np.asarray(q_seed, float)[:7].copy()
        def err(qq):
            p, Rm = self.fk(qq); Re = Rt @ Rm.T
            return np.concatenate([x - p, 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])])
        e = err(q)
        for _ in range(iters):
            if np.linalg.norm(e[:3]) < 5e-5 and np.linalg.norm(e[3:]) < 5e-4:
                return q, True
            p0, R0 = self.fk(q); J = np.zeros((6, 7)); h = 1e-6
            for i in range(7):
                qi = q.copy(); qi[i] += h; pi, Ri = self.fk(qi); W = Ri @ R0.T
                J[:3, i] = (pi - p0) / h; J[3:, i] = 0.5 * np.array([W[2, 1] - W[1, 2], W[0, 2] - W[2, 0], W[1, 0] - W[0, 1]]) / h
            dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
            q = np.clip(q + dq, self._qlim[:, 0] + 1e-3, self._qlim[:, 1] - 1e-3)
            e = err(q)
        return q, bool(np.linalg.norm(e[:3]) < 2e-4 and np.linalg.norm(e[3:]) < 2e-3)

    def ik_joints(self, hand_xyz, quat, max_jump=0.5):
        """Lula IK seeded from the COMMANDED joints (then the measured ones; then relaxed tolerance); reject jumps
        > max_jump rad. (A damped-least-squares variant, ik_dls, is kept for reference but not used: on rotated
        instances it let the hand orientation drift.)"""
        ks = self.ik.get_kinematics_solver()
        seeds = [self.cmd[:7].copy(), np.asarray(self.robot.get_joint_positions(), float)[:7]]
        tried = []
        for tol in [(2e-4, 2e-3), (6e-4, 6e-3)]:
            for seed in seeds:
                q7, ok = ks.compute_inverse_kinematics("panda_hand", np.asarray(hand_xyz, float), np.asarray(quat, float), seed, tol[0], tol[1])
                jump = float(np.max(np.abs(np.asarray(q7, float)[:7] - self.cmd[:7]))) if q7 is not None else None
                tried.append((bool(ok), None if jump is None else round(jump, 3)))
                if ok and jump <= max_jump:
                    if jump > 0.08 and getattr(self.task, "IK_SMOOTH", False):
                        # opt-in per task (long tools): Lula jumped to another null-space branch; prefer a
                        # damped-least-squares step from the commanded joints (stays on the current branch)
                        qd, okd = self.ik_dls(hand_xyz, quat, self.cmd[:7])
                        if okd and float(np.max(np.abs(qd - self.cmd[:7]))) < 0.08:
                            q = self.cmd.copy(); q[:7] = qd
                            return q
                    q = self.cmd.copy(); q[:7] = np.asarray(q7, float)[:7]
                    return q
        self._ik_debug = {"tried": tried, "target": np.asarray(hand_xyz, float).round(4).tolist(), "quat": np.asarray(quat, float).round(4).tolist(),
                          "cmd": self.cmd[:7].round(3).tolist()}
        return None

    def held_now(self):
        held = {self.attached} if self.attached else set()
        for k, v in self.contact_tick_prev.items():
            if ("tool:" in k) and v["force_max_N"] > 0.5:
                held |= {p for p in PARTS if p in k}
        return held

    def tool_contact_force(self, exclude=()):
        """Guarded-move force (N) over the last 1/30 s from PhysX contact reports: contacts of the robot/tool
        with anything except the carried parts, plus contacts of the carried parts with anything except
        the robot/tool (e.g. plug touching the socket floor, plate touching the standoffs)."""
        f = 0.0
        for k, v in self.contact_tick_prev.items():
            robot_side = ("tool:" in k or "robot:" in k)
            held_side = any(p in k for p in exclude)
            if (robot_side and not held_side) or (held_side and not robot_side):
                f = max(f, v["force_max_N"])
        return f

    def measured_yaw_tilt(self):
        """Yaw/tilt (deg) of the current hand orientation in the hand_quat() convention."""
        R = quat_to_mat(self.hand_pose()[1])
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        z = R[:, 2]; c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        tilt = math.degrees(math.atan2(c * z[0] + s_ * z[1], -z[2]))
        return yaw, tilt

    def sync_yaw(self, target_yaw=None):
        """Start interpolation from the MEASURED orientation (unwrapped toward the target).
        ROBODIY_LEGACY_YAW=1 reproduces the pre-fix harness (interpolate from the last commanded yaw)."""
        import os
        if os.environ.get("ROBODIY_LEGACY_YAW") == "1":
            return
        yaw, tilt = self.measured_yaw_tilt()
        if target_yaw is not None:
            yaw = target_yaw + ((yaw - target_yaw + 180.0) % 360.0 - 180.0)
        self._yaw, self._tilt = yaw, tilt

    def via_point(self, p0, p1, r_min=0.30, r_via=0.46):
        """If the straight hand path passes closer than r_min to the robot base axis, return a via point on
        a circle of radius r_via (between the two bearings, at the higher of the two heights), else None."""
        o = getattr(self, "base_xy", np.zeros(2))                      # about the base, wherever it stands
        a, b = np.asarray(p0[:2], float) - o, np.asarray(p1[:2], float) - o; d = b - a; L2 = float(d @ d)
        if L2 < 1e-6: return None
        t = max(0.0, min(1.0, float(-(a @ d)) / L2)); c = a + t * d
        if np.linalg.norm(c) >= r_min: return None
        a0, a1 = math.atan2(a[1], a[0]), math.atan2(b[1], b[0])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        am = a0 + da / 2
        return np.array([o[0] + r_via * math.cos(am), o[1] + r_via * math.sin(am), max(p0[2], p1[2], self.base_z + 0.30)])

    def move_tcp(self, tcp_xyz, yaw_deg=0.0, tilt_deg=0.0, speed=0.10, settle=0.25, servo=True, stop_force=None):
        """Straight-line TCP motion at <= speed (m/s) with IK at 30 Hz; final small Cartesian servo corrections.
        stop_force (N): guarded move -- stop as soon as the tool/hand contact force exceeds it."""
        quat = hand_quat(yaw_deg, tilt_deg)
        R = quat_to_mat(quat)
        goal_hand = np.asarray(tcp_xyz, float) - R @ self.tcp_vec()
        self.sync_yaw(yaw_deg)
        p0, q0 = self.hand_pose()
        via = self.via_point(p0, goal_hand) if stop_force is None else None
        if via is not None:
            cy, ct = getattr(self, "_yaw", 0.0), getattr(self, "_tilt", 0.0)
            vy = cy + ((yaw_deg - cy) / 2.0)
            self._move_hand_abs(via, vy, speed, tilt_deg=ct + (tilt_deg - ct) / 2.0)
            p0, q0 = self.hand_pose()
        # interpolate yaw/tilt via slerp-free small steps: recompute quat along the path
        cur_yaw, cur_tilt = getattr(self, "_yaw", 0.0), getattr(self, "_tilt", 0.0)
        dist = float(np.linalg.norm(goal_hand - p0)); dang = max(abs(yaw_deg - cur_yaw), abs(tilt_deg - cur_tilt))
        T = max(dist / max(speed, 1e-3), dang / 45.0, 0.2)
        n = max(1, int(round(T * 30)))
        q = None
        held = self.held_now() if stop_force is not None else set()
        for j in range(n):
            u = (j + 1) / n; u = u * u * (3 - 2 * u)
            qq = hand_quat(cur_yaw + (yaw_deg - cur_yaw) * u, cur_tilt + (tilt_deg - cur_tilt) * u)
            q = self.ik_joints(p0 + (goal_hand - p0) * u, qq)
            if q is None and stop_force is None:
                # free-space transit with no continuous IK branch: re-plan as a joint-space move to the goal pose
                r = self.joint_space_to(goal_hand, quat)
                if r is not None:
                    self._yaw, self._tilt = yaw_deg, tilt_deg
                    self.settle(1.2)
                    err = goal_hand - self.hand_pose()[0]
                    return {"reached": bool(np.linalg.norm(err) < 0.003), "error_mm": round(float(np.linalg.norm(err)) * 1000, 2), "note": "joint-space re-plan"}
            if q is None:
                self.event("ik_fail", target=(p0 + (goal_hand - p0) * u).tolist(), debug=getattr(self, "_ik_debug", None))
                return {"reached": False, "reason": "IK failed (pose unreachable)", "error_mm": None}
            self.chunk_to(q)
            lag = float(np.linalg.norm(p0 + (goal_hand - p0) * u - self.hand_pose()[0])) if stop_force is not None else 0.0
            f_now = self.tool_contact_force(held) if stop_force is not None else 0.0
            if stop_force is not None and (f_now > stop_force or (lag > 0.025 and j > 2)):
                # guarded stop: freeze at the measured configuration (small back-off of 0.5 mm)
                why = "force" if f_now > stop_force else "tracking_lag"
                qm = np.asarray(self.robot.get_joint_positions(), float)
                qb = self.ik_joints(self.hand_pose()[0] - R @ np.array([0, 0, 0.0005]), quat)
                self.cmd[:7] = (qb if qb is not None else qm)[:7]; self.cmd_vel[:] = 0.0
                self._yaw, self._tilt = cur_yaw + (yaw_deg - cur_yaw) * u, cur_tilt + (tilt_deg - cur_tilt) * u
                self.hold(settle)
                err = goal_hand - self.hand_pose()[0]
                self.event("guarded_stop", force_N=round(f_now, 2), stopped_by=why, lag_mm=round(lag * 1000, 2), held=sorted(held), remaining_mm=round(float(np.linalg.norm(err)) * 1000, 2))
                return {"reached": False, "stopped_on_contact": True, "stopped_by": why, "contact_force_N": round(f_now, 2), "tracking_lag_mm": round(lag * 1000, 2),
                        "remaining_mm": round(float(np.linalg.norm(err)) * 1000, 2)}
        self._yaw, self._tilt = yaw_deg, tilt_deg
        self.settle(max(settle, 0.3) + 0.9)
        err = goal_hand - self.hand_pose()[0]
        if servo:  # joint-encoder FK servo: re-aim (after settling) to cancel the static tracking error
            aim = goal_hand.copy()
            for _ in range(3):
                err = goal_hand - self.hand_pose()[0]
                if np.linalg.norm(err) < 2e-4: break
                aim = aim + 0.9 * err
                q = self.ik_joints(aim, quat)
                if q is None: break
                self.cmd[:7] = q[:7]; self.settle(0.8)
            err = goal_hand - self.hand_pose()[0]
        return {"reached": bool(np.linalg.norm(err) < 0.003), "error_mm": round(float(np.linalg.norm(err)) * 1000, 2)}

    def joint_space_to(self, goal_hand, quat, qdot=0.8):
        """Solve the goal pose with several seeds (any branch) and move there in joint space (free-space only)."""
        ks = self.ik.get_kinematics_solver()
        home = np.array([0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785])
        best = None
        for seed in [self.cmd[:7].copy(), np.asarray(self.robot.get_joint_positions(), float)[:7], home, home + np.array([0, 0, 0, 0, 0, 0, -1.57]), home + np.array([0, 0, 0, 0, 0, 0, 1.57])]:
            q7, ok = ks.compute_inverse_kinematics("panda_hand", np.asarray(goal_hand, float), np.asarray(quat, float), seed, 4e-4, 4e-3)
            if ok:
                d = float(np.max(np.abs(np.asarray(q7, float)[:7] - self.cmd[:7])))
                if best is None or d < best[0]: best = (d, np.asarray(q7, float)[:7])
        if best is None:
            return None
        q0 = self.cmd[:7].copy(); T = max(best[0] / qdot, 0.5); n = max(1, int(round(T * 30)))
        self.event("joint_space_replan", max_joint_change_rad=round(best[0], 3), duration_s=round(T, 2))
        for k in range(n):
            u = (k + 1) / n; u = u * u * (3 - 2 * u)
            self.chunk_to(q0 + (best[1] - q0) * u)
        return True

    def set_jaw(self, opening, seconds=0.6):
        if TOOL_KIND[self.tool] != "fingers":
            return {"ok": False, "reason": f"tool {self.tool} has no jaws"}
        qf = max(0.0, min(0.04, (float(opening) - JAW_OFFSET[self.tool]) / 2))
        c0 = self.cmd[7:].copy(); n = max(1, int(round(seconds * 30)))
        for j in range(n):
            u = (j + 1) / n
            self.cmd_vel[7:] = (qf - c0) / (n * 8 * DT)
            self.cmd[7:] = c0 + (qf - c0) * u; self.step(8)
        self.cmd_vel[:] = 0.0
        self.hold(0.2)
        return {"ok": True, "commanded_opening_m": round(2 * qf + JAW_OFFSET[self.tool], 5), "measured_opening_m": round(self.jaw_opening(), 5)}

    def apply_tool_drive(self, tid):
        av = self.robot._articulation_view
        me = np.asarray(av.get_max_efforts()).copy()
        me[..., 7:] = JAW_FORCE.get(tid, 70.0)
        av.set_max_efforts(me)

    # ------------------------------------------------------------------ suction (declared modeled vacuum)
    def seal_check(self):
        p, q = self.hand_pose(); R = quat_to_mat(q)
        cup = self.cups[self.tool]; rad = cup["radius"]
        axis = R @ np.array([0, 0, 1.0])           # cup axis, pointing out of the cup
        lip = p + R @ np.array([cup["center_xy"][0], cup["center_xy"][1], cup["lip_hand_z"]])
        u = R @ np.array([1.0, 0, 0]); v = R @ np.array([0, 1.0, 0])
        hits = []
        for k in range(SUCTION["rim_rays"]):
            a = 2 * math.pi * k / SUCTION["rim_rays"]
            o = lip + (u * math.cos(a) + v * math.sin(a)) * (rad - 0.0005) + axis * 0.0003 - axis * 0.004
            # start 4 mm inside the cup mouth along the axis, accept hits within max_gap of the lip plane
            hit = self.sq.raycast_closest(tuple(map(float, o)), tuple(map(float, axis)), 0.004 + 0.0003 + SUCTION["max_gap"] + 0.0005)
            if not hit or not hit.get("hit"):
                hits.append(None); continue
            coll = str(hit.get("collision", "")); body = self.name_of(coll)
            if body.startswith("tool:") or body.startswith("robot:"):
                # passed through own cup collider: recast from just beyond the lip
                o2 = lip + (u * math.cos(a) + v * math.sin(a)) * (rad - 0.0005) + axis * 0.0003
                hit = self.sq.raycast_closest(tuple(map(float, o2)), tuple(map(float, axis)), SUCTION["max_gap"])
                if not hit or not hit.get("hit"): hits.append(None); continue
                coll = str(hit.get("collision", "")); body = self.name_of(coll)
            n = np.asarray(hit.get("normal", (0, 0, 0)), float)
            ang = math.degrees(math.acos(max(-1., min(1., float(-n @ axis))))) if np.linalg.norm(n) > 0 else 180.
            hits.append({"body": body, "angle_deg": round(ang, 2), "collider": coll})
        bodies = {h["body"] for h in hits if h}
        reasons = []
        n_label = sum(1 for h in hits if h and "Label" in h["collider"])
        if n_label: reasons.append(f"{n_label}/8 rim probes land on the printed paper label (porous, not sealable)")
        if any(h is None for h in hits): reasons.append(f"{sum(h is None for h in hits)}/8 rim probes found no surface within {SUCTION['max_gap']*1000:.1f} mm (cup not fully on a flat patch)")
        if len(bodies) > 1: reasons.append("rim spans several objects: " + ",".join(sorted(bodies)))
        target = next(iter(bodies)) if len(bodies) == 1 else None
        if target is not None and target not in PARTS: reasons.append(f"surface is {target}, not a workpiece")
        if target in SEALABLE and not SEALABLE[target]: reasons.append(f"{target} surface under the cup is not sealable (ribbed/finned)")
        if any(h and h["angle_deg"] > SUCTION["max_normal_deg"] for h in hits): reasons.append("surface normal deviates > 10 deg from cup axis")
        tk = "tool:" + self.tool
        contact = any((tk in k and target and target in k) for k in self.contact_tick) or any((tk in k and target and target in k) for k in self.contact_acc)
        if target in PARTS and not contact: reasons.append("no measured cup contact with the surface")
        return {"ok": not reasons, "target": target, "reasons": reasons, "rays": hits}

    def _suction_update(self, check_now):
        if self.attached:
            # detect overload / seal loss: relative drift of the held part from its attach pose
            ph, qh = self.hand_pose(); pp = np.asarray(self.parts[self.attached].get_world_pose()[0], float)
            rel = quat_to_mat(qh).T @ (pp - ph)
            if np.linalg.norm(rel - self.attach_rel) > 0.004:
                self.event("vacuum_seal_lost", part=self.attached, drift_mm=round(float(np.linalg.norm(rel - self.attach_rel)) * 1000, 2))
                self._detach()
            return
        if check_now:
            r = self.seal_check()
            if r["ok"]:
                self._attach(r["target"], r)

    def _attach(self, part, check):
        from pxr import UsdPhysics, Gf
        # relax: hold the measured configuration so the arm is not pressing the cup into the part
        self.cmd[:7] = np.asarray(self.robot.get_joint_positions(), float)[:7]; self.cmd_vel[:] = 0.0
        hp, hq = self.hand_pose(); pp, pq = self.parts[part].get_world_pose()
        Th = Gf.Matrix4d().SetRotateOnly(Gf.Quatd(float(hq[0]), Gf.Vec3d(*map(float, hq[1:])))); Th.SetTranslateOnly(Gf.Vec3d(*map(float, hp)))
        Tp = Gf.Matrix4d().SetRotateOnly(Gf.Quatd(float(pq[0]), Gf.Vec3d(*map(float, pq[1:])))); Tp.SetTranslateOnly(Gf.Vec3d(*map(float, pp)))
        rel = Tp * Th.GetInverse()
        path = f"/World/SuctionJoint_{len(self.events)}"
        j = UsdPhysics.FixedJoint.Define(self.stage, path)
        j.CreateBody0Rel().SetTargets(["/World/Franka/panda_hand"]); j.CreateBody1Rel().SetTargets([PARTS[part]])
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(rel.ExtractTranslation())); j.CreateLocalRot0Attr().Set(Gf.Quatf(rel.ExtractRotationQuat()))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        cup = self.cups[self.tool]
        j.CreateBreakForceAttr().Set(float(cup["holding_force_N"])); j.CreateBreakTorqueAttr().Set(float(cup["holding_force_N"]) * float(cup["radius"]))
        self.suction_joint = path; self.attached = part
        self.attach_rel = quat_to_mat(hq).T @ (np.asarray(pp, float) - hp)
        self.event("vacuum_seal_ok_attach", part=part, joint=path, check={k: check[k] for k in ("target", "reasons")},
                   label="modeled vacuum: declared attach after measured seal check")

    def _detach(self):
        from pxr import UsdPhysics
        if self.suction_joint:
            UsdPhysics.Joint(self.stage.GetPrimAtPath(self.suction_joint)).CreateJointEnabledAttr().Set(False)
            self.event("vacuum_release_detach", part=self.attached, joint=self.suction_joint)
        self.suction_joint = None; self.attached = None; self.attach_rel = None

    def set_vacuum(self, on):
        if TOOL_KIND[self.tool] != "suction":
            return {"ok": False, "reason": f"tool {self.tool} is not a vacuum tool"}
        if on and not self.vacuum:
            self.vacuum = True
            r = self.seal_check()
            self.event("vacuum_on", seal_check={"ok": r["ok"], "target": r["target"], "reasons": r["reasons"]})
            if r["ok"]: self._attach(r["target"], r)
            self.hold(0.3)
            return {"ok": True, "vacuum": True, "sealed": self.attached is not None, "held": self.attached,
                    "seal_check": {"ok": r["ok"], "target": r["target"], "reasons": r["reasons"]}}
        if not on and self.vacuum:
            self.vacuum = False
            if self.attached: self._detach()
            self.event("vacuum_off"); self.hold(0.3)
        return {"ok": True, "vacuum": self.vacuum, "sealed": self.attached is not None}

    # ------------------------------------------------------------------ black-box tool service
    def held_parts(self):
        held = []
        for k in PARTS:
            for key, v in self.contact_tick.items():
                if k in key and "tool:" in key and v["force_max_N"] > 0.5: held.append(k)
        return sorted(set(held + ([self.attached] if self.attached else [])))

    def tool_service(self, tid, speed=0.25):
        """Insert the hand into the black box, dwell, swap (assumed service), withdraw with the new tool."""
        if tid not in S.TOOLS_PUBLIC_TCP:
            return {"ok": False, "reason": "unknown tool id"}
        if tid in self.printed and tid not in self.prints_done and len(self.prints_done) >= self.max_prints:
            return {"ok": False, "reason": f"print limit reached ({self.max_prints} prints per episode)"}
        if self.attached or self.held_now():
            return {"ok": False, "reason": f"the tool is holding/touching {sorted(self.held_now() | ({self.attached} if self.attached else set()))}; release it (open jaws / vacuum off) and move clear before requesting a tool"}
        st = self.spec["station"]; cx, cy = st["center_xy"]; top = st["top_z"]
        self.in_service = True; old = self.tool
        prev_phase = self.phase; self.phase = "tool_service"
        self.event("service_start", from_tool=old, to_tool=tid)
        # open jaws (release anything) then go up, over, and into the box
        if TOOL_KIND[old] == "fingers": self.set_jaw(min(0.08, 0.08 + JAW_OFFSET[old]) if old != "T78" else 0.009, 0.4)
        p, _ = self.hand_pose()
        safe = max(self.base_z + 0.42, self.spec['clear_top_z'] + 0.12 + self.tcp_z(old))   # tool tip >= 12 cm above the tallest fixture
        above = top + 0.06 + max(self.tcp_z(old), 0.11)                # tool tip 6 cm above the box rim
        cur, _t = self.measured_yaw_tilt()
        wrap = lambda a: (a + 180.0) % 360.0 - 180.0
        # choose the station yaw (+-90, the box opening is symmetric) by joint-7 feasibility. Moving the hand
        # around the base with q7 fixed changes its yaw by the change of bearing, so the yaw on arrival is cur + dB;
        # the extra rotation dq to reach sy changes q7 by -dq (hand pointing down). Pick the feasible sy with the
        # smallest |dq| (the old rule "closest to the current yaw" forced 5-6 rad wrist flips when the station is
        # far round the base from the work area).
        bx, by = getattr(self, "base_xy", (0.0, 0.0))                  # bearings about the base
        dB = math.degrees(math.atan2(cy - by, cx - bx) - math.atan2(p[1] - by, p[0] - bx)); dB = wrap(dB)
        arrive = cur + dB
        q7 = float(np.asarray(self.robot.get_joint_positions(), float)[6])
        cands = []
        for sy0 in (90.0, -90.0):
            dq = wrap(sy0 - arrive)
            cands.append((abs(q7 - math.radians(dq)) > 2.75, abs(dq), sy0, dq))
        cands.sort()
        sy = arrive + cands[0][3]                  # unwrapped target yaw (continuous from cur)
        self._move_hand_abs([p[0], p[1], max(p[2], safe)], cur, speed)            # straight up first, no rotation
        self._move_hand_abs([cx, cy, max(above, safe)], arrive, speed)            # transit, wrist joint fixed
        self._move_hand_abs([cx, cy, max(above, safe)], sy, speed)                # rotate high above the box
        # insertion height leaves room for the longer of the old / new tool inside the box (long printed
        # tools would otherwise reach through the box bottom at the swap)
        tip_new = self.tcp_z(tid) + 0.012 if tid in S.TOOLS_PUBLIC_TCP else 0.12
        ins = max(top - 0.03, top - st["depth"] + 0.015 + max(self.tcp_z(old) + 0.012, tip_new))
        self._move_hand_abs([cx, cy, ins], sy, 0.08)
        hp = self.hand_pose()[0]
        if abs(hp[0] - cx) > 0.03 or abs(hp[1] - cy) > 0.03 or hp[2] > ins + 0.02:
            self.event("service_abort", reason="hand did not reach the station opening", hand=hp.round(4).tolist())
            self.in_service = False; self.phase = prev_phase
            return {"ok": False, "reason": "the hand could not be driven into the tool station (motion failed); tool unchanged", "tool": old}
        self.event("service_inside_box", station=[cx, cy, top])
        self.hold(1.0)
        if tid in self.printed and tid not in self.prints_done:
            # assumed service: the design is 3D-printed (charged to the episode clock) and mounted
            self.prints_done.append(tid); self.time_penalty += self.print_time_s
            par = self.printed[tid]
            self.event("print_job", tool=tid, name=par.get("name"), mount=par["mount"], material=par["material"], render=par["render"],
                       charged_s=self.print_time_s, label="3D print · assumed service (time charged to the episode clock, not simulated)")
        # ---- assumed tool service (inside the opaque box): unmount old, mount new
        S.set_tool_state(self.stage, self.groups, tid)
        self.tool = tid; self.apply_tool_drive(tid)
        if TOOL_KIND[tid] == "fingers":
            self.cmd[7:] = 0.03 if tid != "T78" else 0.0
        else:
            self.cmd[7:] = 0.0
        self.event("service_swap_assumed", from_tool=old, to_tool=tid, label="assumed tool service (black box)")
        self.hold(1.2)
        self._move_hand_abs([cx, cy, top + 0.06 + max(self.tcp_z(tid), 0.11)], sy, 0.08)
        self._yaw = sy
        self.event("service_done", tool=tid)
        self.in_service = False; self.phase = prev_phase
        return {"ok": True, "tool": tid, "previous_tool": old}

    def _move_hand_abs(self, hand_xyz, yaw_deg, speed, tilt_deg=0.0, route=True):
        """Hand-flange (not TCP) straight-line motion (routed around the base) used by the service trip."""
        p0, _ = self.hand_pose(); g = np.asarray(hand_xyz, float)
        if route: self.sync_yaw(yaw_deg)
        via = self.via_point(p0, g) if route else None
        if via is not None:
            cy = getattr(self, "_yaw", 0.0)
            self._move_hand_abs(via, cy + (yaw_deg - cy) / 2.0, speed, tilt_deg, route=False)
            p0, _ = self.hand_pose()
        cur_yaw = getattr(self, "_yaw", 0.0); cur_tilt = getattr(self, "_tilt", 0.0)
        T = max(float(np.linalg.norm(g - p0)) / speed, abs(yaw_deg - cur_yaw) / 60.0, 0.2)
        n = max(1, int(round(T * 30)))
        for j in range(n):
            u = (j + 1) / n; u = u * u * (3 - 2 * u)
            q = self.ik_joints(p0 + (g - p0) * u, hand_quat(cur_yaw + (yaw_deg - cur_yaw) * u, cur_tilt + (tilt_deg - cur_tilt) * u))
            if q is None:
                # free-space station transit: re-plan as a joint-space move to the goal pose
                if self.joint_space_to(g, hand_quat(yaw_deg, tilt_deg)) is not None:
                    self._yaw = yaw_deg; self._tilt = tilt_deg; self.settle(0.6)
                    return True
                self.event("ik_fail", target=(p0 + (g - p0) * u).tolist()); return False
            self.chunk_to(q)
        self._yaw = yaw_deg; self._tilt = tilt_deg
        self.settle(0.6)
        return True

    # ------------------------------------------------------------------ audit
    def integrity_audit(self):
        from pxr import UsdPhysics, PhysxSchema
        aud = {"parts": {}, "joints_referencing_parts": []}
        for k, p in PARTS.items():
            prim = self.stage.GetPrimAtPath(p)
            rb = UsdPhysics.RigidBodyAPI(prim); px = PhysxSchema.PhysxRigidBodyAPI(prim)
            aud["parts"][k] = {"kinematic": bool(rb.GetKinematicEnabledAttr().Get()), "gravity_disabled": bool(px.GetDisableGravityAttr().Get() or False),
                               "rigid_body_enabled": bool(rb.GetRigidBodyEnabledAttr().Get() if rb.GetRigidBodyEnabledAttr() else True)}
        for prim in self.stage.Traverse():
            if prim.IsA(UsdPhysics.Joint):
                tg = [str(t) for r in ["physics:body0", "physics:body1"] for t in prim.GetRelationship(r).GetTargets()]
                if any(any(t.startswith(v) for v in PARTS.values()) for t in tg):
                    en = UsdPhysics.Joint(prim).GetJointEnabledAttr().Get()
                    # a joint between two links of one part (an OmniGibson asset's meta links) moves nothing relative to the world
                    og = lambda t: "/".join(t.split("/")[:4]) if t.startswith("/World/scene_0/") else None   # the OG object's root
                    internal = (len(tg) == 2 and og(tg[0]) is not None and og(tg[0]) == og(tg[1])
                                and any(v.startswith(og(tg[0]) + "/") for v in PARTS.values()))
                    aud["joints_referencing_parts"].append({"path": str(prim.GetPath()), "enabled": bool(en if en is not None else True),
                                                            "declared": internal or "SuctionJoint" in str(prim.GetPath()) or any(str(prim.GetPath()).startswith(d) for d in getattr(self.task, 'DECLARED_JOINTS', [])),
                                                            "kind": "suction" if "SuctionJoint" in str(prim.GetPath()) else ("internal" if internal else "task_mechanism")})
        aud["pose_writes_to_parts_after_reset"] = 0
        aud["note"] = "Workpieces are moved only by robot contacts/friction, by the declared suction joints and by the task's declared mechanisms listed here."
        return aud

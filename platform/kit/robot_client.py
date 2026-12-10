"""Client of the robot service (interactive mode). Standard library only; import it in your own Python, or use ./robot.

    from robot_client import connect
    robot = connect()                       # the service of this episode
    print(robot.observe())                  # robot state and the wrist force/torque reading
    shots = robot.look(["overview", "wrist"], save_dir="views")   # images and depth, saved as files
    robot.move_hand(0.45, 0.10, 1.05, speed=0.10)
    robot.request_tool("D:my_tool")         # uploads designs/my_tool/, prints it (once) and mounts it
    robot.finish()

The methods have the names and arguments of the robot API in api_reference.md: observe, look, inspect_tools,
request_tool, move_hand, move_joints, set_jaws, set_vacuum, wait, caption, finish (and use_arm in a two-arm task). Each
returns the service's reply (a dict). Nothing is graded but the episode itself: every motion you request happens in the scene that is graded.
"""
import base64, json, os, time, urllib.error, urllib.request
from pathlib import Path

URLS = [u for u in (os.environ.get("ROBODIY_ROBOT_URL"), "http://localhost:8765", "http://sim:8765") if u]
DESIGNS_DIR = Path(os.environ.get("ROBODIY_DESIGNS", "/app/output/designs"))


class RobotError(RuntimeError):
    pass


class Robot:
    def __init__(self, url):
        self.url = url.rstrip("/")

    def call(self, path, body=None, timeout=3600):
        data = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=data, method="POST" if body is not None else "GET",
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return json.loads(r.read() or b"{}")
        except urllib.error.HTTPError as e:
            try:
                return json.loads(e.read() or b"{}")
            except Exception:
                raise RobotError(f"{path}: HTTP {e.code}")

    # ------------------------------------------------------------------ sensing
    def spec(self):
        return self.call("/spec")

    def observe(self):
        return self.call("/observe", {})

    def look(self, cameras=None, depth=True, save_dir=None):
        """Camera images. With save_dir, writes <camera>.png, <camera>_depth.npy (float32 metres; 0 = no reading) and
        <camera>.json (K, T_world_cam) there and returns their paths; without it returns the raw reply."""
        r = self.call("/look", {"cameras": cameras, "depth": bool(depth)})
        if not save_dir or not r.get("ok", True):
            return r
        d = Path(save_dir); d.mkdir(parents=True, exist_ok=True)
        out = {}
        for name, c in r.get("cameras", {}).items():
            (d / f"{name}.png").write_bytes(base64.b64decode(c["rgb_png_b64"]))
            meta = {k: c[k] for k in ("K", "T_world_cam", "width", "height")}
            if "depth_f16_b64" in c:
                import numpy as np
                z = np.frombuffer(base64.b64decode(c["depth_f16_b64"]), dtype=np.float16).reshape(c["height"], c["width"])
                np.save(d / f"{name}_depth.npy", z.astype(np.float32))
            (d / f"{name}.json").write_text(json.dumps(meta, indent=1))
            out[name] = {"png": str(d / f"{name}.png"), "depth_npy": str(d / f"{name}_depth.npy") if "depth_f16_b64" in c else None,
                         "meta": str(d / f"{name}.json")}
        return {"ok": True, "time_s": r.get("time_s"), "files": out}

    def inspect_tools(self):
        return self.call("/spec").get("tools")

    # ------------------------------------------------------------------ acting
    def upload_design(self, name, folder=None):
        dd = Path(folder) if folder else DESIGNS_DIR / name
        if not (dd / "design.json").is_file():
            raise RobotError(f"{dd}/design.json not found")
        files = {str(p.relative_to(dd)): base64.b64encode(p.read_bytes()).decode()
                 for p in sorted(dd.rglob("*")) if p.is_file() and "printer_report" not in p.parts and "__pycache__" not in p.parts}
        return self.call("/design", {"name": name, "files": files})

    def request_tool(self, tool_id):
        tool_id = str(tool_id)
        if tool_id.startswith("D:"):
            up = self.upload_design(tool_id[2:])
            if not up.get("ok") and "already printed" not in str(up.get("reason", "")):
                return up
        return self.call("/request_tool", {"tool_id": tool_id})

    def move_hand(self, x, y, z, yaw_deg=0.0, tilt_deg=0.0, speed=0.10, stop_on_contact_N=None):
        return self.call("/move_hand", {"x": x, "y": y, "z": z, "yaw_deg": yaw_deg, "tilt_deg": tilt_deg, "speed": speed,
                                        "stop_on_contact_N": stop_on_contact_N})

    def move_joints(self, q, duration=2.0):
        return self.call("/move_joints", {"q": list(map(float, q)), "duration": duration})

    def set_jaws(self, opening_m):
        return self.call("/set_jaws", {"opening_m": opening_m})

    def set_vacuum(self, on):
        return self.call("/set_vacuum", {"on": bool(on)})

    def wait(self, seconds):
        return self.call("/wait", {"seconds": seconds})

    def use_arm(self, arm):
        """Two-arm tasks only: "right" (the default) or "left", the arm that the following requests drive."""
        return self.call("/use_arm", {"arm": arm})

    def caption(self, text, focus_xyz=None, closeup=True):
        return self.call("/caption", {"text": text, "focus_xyz": focus_xyz, "closeup": closeup})

    def finish(self):
        return self.call("/finish", {})


def connect(wait_s=600):
    """The robot service of this episode (it may take a minute to start)."""
    t0 = time.time(); last = None
    while time.time() - t0 < wait_s:
        for u in URLS:
            try:
                with urllib.request.urlopen(u + "/spec", timeout=10) as r:
                    json.loads(r.read())
                    return Robot(u)
            except Exception as e:
                last = e
        time.sleep(3)
    raise RobotError(f"the robot service did not answer at {URLS} within {wait_s} s ({last})")

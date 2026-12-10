"""Render still images of a task scene (overview candidates, close-ups, model-facing scene_*.jpg) for visual review.
usage: run_isaac.sh -m robodiy_sim.stills --task-dir <scene dir> --out <dir> [--seed S] [--views a,b,c] [--no-backdrop]"""
import argparse, json, sys, time
from pathlib import Path
import numpy as np
ap = argparse.ArgumentParser()
ap.add_argument("--task-dir", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--seed", type=int, default=None); ap.add_argument("--views", default="all")
ap.add_argument("--no-backdrop", action="store_true"); ap.add_argument("--tool", default="T00")
ap.add_argument("--res", type=int, nargs=2, default=[1920, 1080])
ap.add_argument("--variant", default=None)
a = ap.parse_args()
from robodiy_sim import build as B
app = B.start_app(a.out)
import imageio.v2 as imageio
from robodiy_sim import author as S
from robodiy_sim import render_quality as rq
from isaacsim.core.utils.types import ArticulationAction
t0 = time.time()
T = B.load_task(a.task_dir)
seed = T.PRACTICE_SEED if a.seed is None else a.seed
spec = T.make_spec(seed) if not a.variant else T.make_spec(seed, variant=a.variant)
H = B.build_world(T, spec, backdrop=not a.no_backdrop)
world, stage, robot, groups = H["world"], H["stage"], H["robot"], H["groups"]
S.set_tool_state(stage, groups, a.tool)
world.reset()
q0 = np.array(T.Q0); robot.set_joint_positions(q0); robot.set_joints_default_state(positions=q0)
ctrl = robot.get_articulation_controller()
ctrl2 = None
if getattr(T, "BIMANUAL", False):          # two-arm tasks (T14): pose the second arm too
    q0l = np.array(T.Q0_LEFT); H["robot2"].set_joint_positions(q0l); H["robot2"].set_joints_default_state(positions=q0l)
    ctrl2 = H["robot2"].get_articulation_controller()
for _ in range(120):
    ctrl.apply_action(ArticulationAction(joint_positions=q0))
    if ctrl2 is not None: ctrl2.apply_action(ArticulationAction(joint_positions=np.array(T.Q0_LEFT)))
    world.step(render=False)
try:
    rq.wait_for_assets(app, timeout_s=500.)
except Exception as e:
    print("WARN warmup", e, flush=True)
views = T.still_views(spec)
names = list(views) if a.views == "all" else a.views.split(",")
cam, rp, ann = B.make_camera(stage, "/World/StillCam", tuple(a.res))
res = {"seed": seed, "info": H["info"].get("scene", {})}
first = True
for k in names:
    e, t, f = views[k]
    B.aim_camera(cam, e, t, f)
    img = B.grab(ann, tuple(a.res), 24 if first else 10); first = False
    imageio.imwrite(f"{a.out}/{k}.jpg", img, quality=92)
    res[k] = {"eye": e, "target": t, "focal": f, "metrics": rq.image_metrics(img)}
    print("STILL", k, flush=True)
res["wall_s"] = time.time() - t0
json.dump(res, open(f"{a.out}/stills.json", "w"), indent=1, default=str)
print("STILLS_DONE", res["wall_s"], flush=True)
app.close()

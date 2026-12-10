"""Compose an episode's video from its rendered frames, kept simple: the wide camera, a small close-up while the robot
works, ONE short caption line saying what step this is, and a brief picture of each tool when it is 3D-printed.

  python -m robodiy_sim.compose_video <episode_dir> <out.mp4> [--kind oracle|pilot] [--model-label "..."]

Captions: the reference solution's own api.caption() lines (--kind oracle); for any other program, the tool in use
and the tool station's actions (the program's code is not paraphrased). The first seconds show the goal, the last
show the verifier's verdict in one line.
"""
import argparse, json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import imageio.v2 as imageio

ap = argparse.ArgumentParser()
ap.add_argument("ep"); ap.add_argument("out")
ap.add_argument("--kind", default="oracle", choices=["oracle", "pilot"])
ap.add_argument("--model-label", default="")
ap.add_argument("--fps", type=int, default=15)
ap.add_argument("--instance-note", default="")
args = ap.parse_args()
EP = Path(args.ep)
F = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
font = ImageFont.truetype(F, 32)
font_small = ImageFont.truetype(F, 24)
W, H = 1920, 1080
meta = [json.loads(l) for l in (EP / "frame_meta.jsonl").read_text().splitlines() if l.strip()]
EVENTS = json.loads((EP / "events.json").read_text()) if (EP / "events.json").exists() else []
ver = json.loads((EP / "verifier_result.json").read_text()) if (EP / "verifier_result.json").exists() else None
TM = json.loads((EP / "task_meta.json").read_text())


def tool_name(tool):
    return "stock fingers" if tool in ("T00", "", None) else (f"printed tool “{tool[2:]}”" if str(tool).startswith("D_") else str(tool))


# the step line of every frame
prints = {int(e.get("frame", 0)): e for e in EVENTS if e.get("kind") == "print_job"}
services = sorted((int(e.get("frame", 0)), e.get("to_tool")) for e in EVENTS if e.get("kind") == "service_start")


def service_target(i, current):
    """The tool a service trip is fetching (frame meta holds the tool still mounted until the swap)."""
    to = [t for f, t in services if f <= i]
    return to[-1] if to else current


for k, m in enumerate(meta):
    cap = (m.get("caption") or "").strip() if args.kind == "oracle" else ""
    if m.get("in_service"):
        cap = cap or f"Tool station: mounting the {tool_name(service_target(m.get('i', k), m.get('tool')))}"
    if not cap:
        cap = f"Working with the {tool_name(m.get('tool'))}"
    m["line"] = cap[0].upper() + cap[1:]
    m["show_pip"] = bool(m.get("show_pip", True)) and not m.get("in_service") and m.get("phase") not in ("settle", "post_finish_hold")


def pill(d, x, y, text, f=font, pad=(22, 12)):
    w = d.textlength(text, font=f); h = f.size
    d.rounded_rectangle((x, y, x + w + 2 * pad[0], y + h + 2 * pad[1]), radius=14, fill=(0, 0, 0, 150))
    d.text((x + pad[0], y + pad[1] - 2), text, font=f, fill=(255, 255, 255))


def render_inset(ev):
    """The printer's render of a printed tool, as a small card with one line under it."""
    p = Path(ev.get("render") or "")
    if not p.exists():
        return None
    r = Image.open(p).convert("RGB")
    r = r.crop((0, int(r.size[1] * 0.08), r.size[0], r.size[1]))          # drop the plot's own title line
    r.thumbnail((560, 300))
    label = f"3D-printed: “{ev.get('name')}” ({str(ev.get('mount', '')).replace('_', ' ')}, {ev.get('material', '')})"
    card = Image.new("RGBA", (max(r.size[0], 40 + int(ImageDraw.Draw(r).textlength(label, font=font_small))) + 24,
                              r.size[1] + 68), (255, 255, 255, 235))
    card.paste(r, ((card.size[0] - r.size[0]) // 2, 12))
    ImageDraw.Draw(card).text((14, r.size[1] + 24), label, font=font_small, fill=(20, 20, 20))
    return card


INSETS = {}                                                     # frame -> card, for 5 s from each print
for f0, ev in prints.items():
    card = render_inset(ev)
    if card is not None:
        for k in range(f0, f0 + 5 * args.fps):
            INSETS[k] = card


def frame(i, line=None):
    m = meta[i]
    im = Image.open(EP / "frames" / f"main_{i:05d}.jpg").convert("RGB")
    if m.get("show_pip") and (EP / "frames" / f"pip_{i:05d}.jpg").exists():
        pip = Image.open(EP / "frames" / f"pip_{i:05d}.jpg").convert("RGB").resize((560, 315), Image.LANCZOS)
        x0, y0 = W - 560 - 32, H - 315 - 32
        ImageDraw.Draw(im).rectangle((x0 - 2, y0 - 2, x0 + 561, y0 + 316), fill=(240, 240, 240))
        im.paste(pip, (x0, y0))
    ov = Image.new("RGBA", im.size, (0, 0, 0, 0)); d = ImageDraw.Draw(ov)
    pill(d, 32, H - 32 - font.size - 24, line or m["line"])
    if i in INSETS:
        ov.alpha_composite(INSETS[i], (W - INSETS[i].size[0] - 32, 32))
    return Image.alpha_composite(im.convert("RGBA"), ov).convert("RGB")


w = imageio.get_writer(args.out, fps=args.fps, codec="libx264", quality=7, macro_block_size=8,
                       ffmpeg_params=["-pix_fmt", "yuv420p", "-preset", "veryfast"])
n_out = 0
goal = "Task: " + TM.get("goal", "")
for i in range(len(meta)):
    w.append_data(np.asarray(frame(i, goal if i < 3 * args.fps else None))); n_out += 1
if ver is not None and meta:
    failed = [k for k, v in (ver.get("predicates") or {}).items() if not (v.get("ok") if isinstance(v, dict) else v)]
    verdict = "Verifier: success" if ver.get("success") else "Verifier: failed (" + ", ".join(failed[:3]) + ")"
    last = frame(len(meta) - 1, verdict)
    for _ in range(3 * args.fps):
        w.append_data(np.asarray(last)); n_out += 1
w.close()
print("COMPOSED", args.out, n_out, "frames", n_out / args.fps, "s")

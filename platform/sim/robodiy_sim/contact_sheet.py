"""Short contact sheet of a recorded T3 episode (instead of a full video): 12 frames of the graded run, picked at
the API calls that matter (tool requests, vacuum, jaws, finish) and filled up evenly in time, plus the renders of
the solver's printed designs and the verifier verdict.
usage: python contact_sheet.py <episode_dir> <out.jpg> [--title "..."]
"""
import argparse, json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ap = argparse.ArgumentParser(); ap.add_argument("ep"); ap.add_argument("out"); ap.add_argument("--title", default="")
a = ap.parse_args(); ep = Path(a.ep)
F = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"; FB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
f_t = ImageFont.truetype(FB, 30); f_s = ImageFont.truetype(F, 20); f_b = ImageFont.truetype(FB, 20)

meta = [json.loads(l) for l in (ep / "frame_meta.jsonl").read_text().splitlines()] if (ep / "frame_meta.jsonl").exists() else []
calls = [json.loads(l) for l in (ep / "api_calls.jsonl").read_text().splitlines()] if (ep / "api_calls.jsonl").exists() else []
vr = json.loads((ep / "verifier_result.json").read_text()) if (ep / "verifier_result.json").exists() else {}
N, COLS, TW, TH = 12, 4, 480, 270
frames = [m for m in meta if (ep / "frames" / f"main_{m['i']:05d}.jpg").exists()]
picks = []
if frames:
    ts = [m["t"] for m in frames]
    def nearest(t):
        return min(range(len(ts)), key=lambda k: abs(ts[k] - t))
    key_t = [c["t"] for c in calls if c["call"] in ("request_tool", "set_vacuum", "set_jaws", "finish")]
    want = {0, len(frames) - 1} | {nearest(t) for t in key_t}
    want = sorted(want)
    if len(want) > N:   # keep start/end, thin the key calls evenly
        inner = want[1:-1]; step = len(inner) / (N - 2)
        want = [want[0]] + [inner[int(k * step)] for k in range(N - 2)] + [want[-1]]
    while len(want) < min(N, len(frames)):   # fill the largest time gap
        gaps = [(ts[want[k + 1]] - ts[want[k]], k) for k in range(len(want) - 1)]
        g, k = max(gaps)
        mid = nearest((ts[want[k]] + ts[want[k + 1]]) / 2)
        if mid in want: break
        want = sorted(want + [mid])
    picks = [frames[k] for k in want]

designs = sorted((ep / "printed").glob("*/render.png")) if (ep / "printed").exists() else []
rows = (len(picks) + COLS - 1) // COLS
HDR = 110; DES_H = 300 if designs else 0
W = COLS * TW; H = HDR + rows * (TH + 28) + DES_H + 10
img = Image.new("RGB", (W, H), (24, 26, 30)); d = ImageDraw.Draw(img)
ok = vr.get("success")
d.text((14, 10), a.title or ep.name, font=f_t, fill=(240, 240, 240))
d.text((14, 52), f"verifier: {'SUCCESS' if ok else 'FAILURE'}" if vr else "verifier: (no result)", font=f_b,
       fill=(120, 220, 120) if ok else (240, 110, 100))
fails = [k for k, v in (vr.get("predicates") or {}).items() if not v.get("ok")]
d.text((14, 80), ("failed: " + ", ".join(fails)) if fails else "all predicates pass" if vr else "", font=f_s, fill=(210, 210, 210))
for n, m in enumerate(picks):
    r, c = divmod(n, COLS); x, y = c * TW, HDR + r * (TH + 28)
    im = Image.open(ep / "frames" / f"main_{m['i']:05d}.jpg").convert("RGB").resize((TW, TH))
    img.paste(im, (x, y))
    cur = [c for c in calls if c["t"] <= m["t"] + 0.5 and c["call"] not in ("observe", "inspect_tools", "snapshot")]
    what = (f"{cur[-1]['call']}({', '.join(str(v) for v in cur[-1]['args'].values())[:22]})" if cur and m["t"] > 0.5 else m.get("phase") or "")
    cap = f"t={m['t']:.0f}s  {m.get('tool', '')}  {what}"
    d.text((x + 6, y + TH + 3), cap[:48], font=f_s, fill=(220, 220, 220))
if designs:
    y0 = HDR + rows * (TH + 28) + 6
    d.text((14, y0), "solver's printed designs (printer renders):", font=f_b, fill=(240, 240, 240))
    x = 14
    for p in designs:
        im = Image.open(p).convert("RGB"); im.thumbnail((360, 250)); img.paste(im, (x, y0 + 30))
        d.text((x, y0 + 30 + im.size[1] - 24), "D:" + p.parent.name, font=f_b, fill=(20, 20, 20))
        x += im.size[0] + 16
img.save(a.out, quality=88)
print("contact sheet:", a.out, f"{len(picks)} frames, {len(designs)} designs")

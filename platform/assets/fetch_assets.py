#!/usr/bin/env python3
"""Fetch every third-party asset the simulator image carries, into one directory that `robodiy platform build`
copies into robodiy-isaac51 (so no run ever needs the network). Nothing fetched here is redistributed by this
repository: each user's build downloads it from the creators' official endpoints.

  python3 -I fetch_assets.py <out dir> [--only robodojo|textures|nvidia]

  robodojo/   the Franka USD and one material from the RoboDojo dataset on Hugging Face (Apache-2.0)
  textures/   CC0 textures and HDRIs from Poly Haven and ambientCG
  nvidia/     a mirror of the NVIDIA Isaac Sim 5.1 content listed in nvidia_assets.txt, with every file each one
              references (USD layers, MDL modules, textures), in the bucket's own layout (NVIDIA Isaac Sim terms)

Writes <out>/MANIFEST.json (path, bytes, sha256 of every file). Downloads data only; nothing is executed. The NVIDIA
dependency walk needs usd-core (pxr): the image runs this with the printer venv's Python.
"""
import hashlib, io, json, posixpath, re, sys, urllib.parse, urllib.request, zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
HF = "https://huggingface.co/datasets/RoboDojo-Benchmark/RoboDojo/resolve/main/"
HF_TREE = "https://huggingface.co/api/datasets/RoboDojo-Benchmark/RoboDojo/tree/main/"
ROBODOJO_DIRS = ["Assets/Robots/franka", "Assets/Material/material_0564"]
PH = "https://dl.polyhaven.org/file/ph-assets"
TEXTURES = {
    "university_workshop_2k.hdr": f"{PH}/HDRIs/hdr/2k/university_workshop_2k.hdr",
    "polyhaven/empty_warehouse_01_2k.hdr": f"{PH}/HDRIs/hdr/2k/empty_warehouse_01_2k.hdr",
    **{f"{a}/{a}_{k}_2k.jpg": f"{PH}/Textures/jpg/2k/{a}/{a}_{s}_2k.jpg"
       for a in ("concrete_floor_worn_001", "rusty_painted_metal")
       for k, s in (("Diffuse", "diff"), ("Rough", "rough"), ("nor_gl", "nor_gl"))},
}
TEXTURE_ZIPS = {f"ambientCG/{n}_2K-JPG": f"https://ambientcg.com/get?file={n}_2K-JPG.zip" for n in ("Metal009", "Metal029")}
NVIDIA = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
USD_EXT = (".usd", ".usda", ".usdc", ".usdz")
TEX_RE = r'"([^"]+\.(?:png|jpg|jpeg|exr|hdr|tga|dds))"'


def get(url, timeout=300):
    req = urllib.request.Request(url, headers={"User-Agent": "robodiy-fetch-assets"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def save(path, data, manifest, root):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    manifest[str(path.relative_to(root))] = {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}


def fetch_robodojo(out, manifest):
    def walk(d):
        for e in json.loads(get(HF_TREE + urllib.parse.quote(d))):
            if e["type"] == "directory":
                yield from walk(e["path"])
            else:
                yield e["path"]
    for d in ROBODOJO_DIRS:
        for p in walk(d):
            dst = out / "robodojo" / p
            if not dst.exists():
                save(dst, get(HF + urllib.parse.quote(p)), manifest, out)
            else:
                manifest[str(dst.relative_to(out))] = {"bytes": dst.stat().st_size, "sha256": hashlib.sha256(dst.read_bytes()).hexdigest()}
    print("robodojo: done", flush=True)


def fetch_textures(out, manifest):
    for rel, url in TEXTURES.items():
        save(out / "textures" / rel, get(url), manifest, out)
    for rel, url in TEXTURE_ZIPS.items():
        with zipfile.ZipFile(io.BytesIO(get(url))) as z:
            for m in z.namelist():
                if m.lower().endswith((".jpg", ".png")) and "/" not in m.strip("/"):
                    save(out / "textures" / rel / m, z.read(m), manifest, out)
    print("textures: done", flush=True)


def refs_of(path, data):
    """Asset paths a USD layer or an MDL module references (relative to the file itself, or absolute URLs)."""
    refs = []
    if path.suffix.lower() in USD_EXT:
        from pxr import Sdf
        lay = Sdf.Layer.FindOrOpen(str(path))
        if lay is not None:
            refs = [a or b for a, b in re.findall(r"@@@(.*?)@@@|@([^@\n]*)@", lay.ExportToString()) if (a or b)]
    elif path.suffix.lower() == ".mdl":
        src = data.decode(errors="ignore")
        refs = re.findall(TEX_RE, src)
        for dots, mod in re.findall(r"(?:using|import)\s+((?:\.\.?::)+)((?:[A-Za-z0-9_]+::)*[A-Za-z0-9_]+)", src):
            parts = [x for x in mod.split("::") if x and x != "*"]
            up = dots.count("..::")
            refs.append("/".join([".."] * up + parts) + ".mdl")
            if len(parts) > 1:
                refs.append("/".join([".."] * up + parts[:-1]) + ".mdl")
    return refs


def fetch_nvidia(out, manifest, max_gb=4.0):
    roots = [l.split("#")[0].strip() for l in (HERE / "nvidia_assets.txt").read_text().splitlines()]
    todo, seen, external, total = [r for r in roots if r], set(), set(), 0
    while todo:
        rel = posixpath.normpath(todo.pop())
        if rel in seen:
            continue
        seen.add(rel)
        dst = out / "nvidia" / rel
        try:
            data = dst.read_bytes() if dst.exists() else get(NVIDIA + urllib.parse.quote(rel), timeout=120)
        except Exception as e:
            external.add(f"{rel}  (download failed: {type(e).__name__})")
            continue
        total += len(data)
        if total > max_gb * 1e9:
            raise SystemExit(f"nvidia mirror over {max_gb} GB: check nvidia_assets.txt")
        save(dst, data, manifest, out)
        for a in refs_of(dst, data):
            a = a.split("<")[0].strip()
            if not a or a.startswith(("omniverse://", "file:")) or "{" in a or a.startswith("/"):
                external.add(a); continue
            if a.startswith("http"):
                (todo.append(urllib.parse.unquote(a[len(NVIDIA):])) if a.startswith(NVIDIA) else external.add(a))
                continue
            if not posixpath.splitext(a)[1]:        # built-in MDL modules (OmniPBR.mdl ships with Kit) and the like
                external.add(a); continue
            todo.append(posixpath.join(posixpath.dirname(rel), a))
    (out / "nvidia" / "EXTERNAL.json").write_text(json.dumps(sorted(external), indent=1))
    print(f"nvidia: {len([k for k in manifest if k.startswith('nvidia/')])} files, {total / 1e6:.0f} MB, "
          f"{len(external)} references left to the runtime (built-in MDL and the like)", flush=True)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    out = Path(args[0]).resolve(); out.mkdir(parents=True, exist_ok=True)
    only = sys.argv[sys.argv.index("--only") + 1] if "--only" in sys.argv else None
    mf = out / "MANIFEST.json"
    manifest = json.loads(mf.read_text()) if mf.exists() else {}
    for name, fn in (("robodojo", fetch_robodojo), ("textures", fetch_textures), ("nvidia", fetch_nvidia)):
        if only in (None, name):
            fn(out, manifest)
    mf.write_text(json.dumps(manifest, indent=1, sort_keys=True))
    print(f"assets in {out}: {len(manifest)} files, {sum(m['bytes'] for m in manifest.values()) / 1e6:.0f} MB")


if __name__ == "__main__":
    main()

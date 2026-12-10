"""`robodiy pack`: the task's private part in one zip, for the maintainers.

A task's reference solution, its controls and the records of the gate's episodes never enter the public repository
(docs/task-format.md). The contributor keeps them in private/<name>/ (git-ignored), runs `robodiy check` (which writes
the episodes' records there and the public summary to gate/report.json), opens the pull request with the task, and then
runs `robodiy pack tasks/<name>-standard --pr <number>`. It writes private/<name>-reference.zip and says where to send
it. The maintainers unpack it into their private/ (or the store ROBODIY_PRIVATE points at), run `robodiy review` (the
zip must match the pull request's gate/report.json), and merge.
"""
import zipfile
from pathlib import Path

from .evidence import EVIDENCE, private_digest
from .task import EMAIL, PRIVATE_FILES

NEEDED = PRIVATE_FILES + [f"{EVIDENCE}/trials/oracle1/final.json", f"{EVIDENCE}/trials/oracle2/final.json"]


def pack(task, pr=None):
    src = task.private_dir
    missing = [rel for rel in NEEDED if not (src / rel).is_file()]
    if missing:
        raise SystemExit(f"{src}: missing {', '.join(missing)} (write the reference and the controls there, then run "
                         f"`robodiy check tasks/{task.dir.name}`, which records the gate's episodes there)")
    rep = task.dir / EVIDENCE / "report.json"
    if not rep.is_file():
        raise SystemExit(f"tasks/{task.dir.name}/{EVIDENCE}/report.json missing: run `robodiy check tasks/{task.dir.name}`")
    import json
    want = json.loads(rep.read_text()).get("private_digest")
    if want != private_digest(task):
        raise SystemExit(f"{src} changed after the gate (gate/report.json has another private_digest): run "
                         f"`robodiy check tasks/{task.dir.name}` again")
    out = src.parent / f"{task.base}-reference.zip"
    files = sorted(p for p in src.rglob("*") if p.is_file() and "__pycache__" not in p.parts and p.suffix not in (".pyc", ".zip"))
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for p in files:
            z.write(p, f"{task.base}/{p.relative_to(src)}")
    kb = out.stat().st_size / 1024
    subject = f"{task.base} PR #{pr}" if pr else f"{task.base} PR #<number of your pull request>"
    print(f"wrote {out} ({kb:.0f} KB, {len(files)} files: the reference, the controls, the gate's episodes)\n"
          f"Email it to {EMAIL} with the subject \"{subject}\". It is private: do not attach it to the pull request, "
          f"do not commit it, do not post it anywhere else.")
    return out

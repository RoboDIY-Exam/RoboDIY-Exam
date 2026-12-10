"""`robodiy index`: tasks/README.md, the list of tasks and how many each contributor has authored, written from every
task's task.toml ([metadata] title, setting, diy, hidden_property, authors). The maintainers run it after merging a
task and commit the file; contributors leave it alone."""
from collections import Counter

from .task import REPO, find_tasks

HEAD = """# Tasks

Two Harbor task folders per task, `tasks/<name>-standard/` and its derived twin `tasks/<name>-privileged/`
([docs/task-format.md](../docs/task-format.md)). `harbor run -p tasks ...` runs all of them; `robodiy lint` checks
all of them. To add one, see [CONTRIBUTING.md](../CONTRIBUTING.md).

This file is written by `robodiy index` from the tasks' `task.toml`.
"""


def _cell(x):
    return str(x).replace("|", "/").replace("\n", " ").strip()


def index_text():
    tasks = sorted(find_tasks(twins=False), key=lambda t: t.base)
    who = Counter()
    rows = []
    for t in tasks:
        m = t.meta
        setting = m.get("setting_other") if m.get("setting") == "other" else m.get("setting")
        authors = [a for a in m.get("authors", []) if str(a).strip()]
        who.update(authors)
        rows.append(f"| [{t.base}]({t.dir.name}/README.md) | {_cell(m.get('title', ''))} | {_cell(setting)} | "
                    f"×{m.get('diy', '?')} | {_cell('; '.join(m.get('hidden_property', [])))} | {_cell(', '.join(authors))} |")
    out = [HEAD, f"## {len(tasks)} task{'s' if len(tasks) != 1 else ''}\n",
           "| Task | Title | Setting | DIY | Hidden property | Authors |", "|---|---|---|---|---|---|", *rows, ""]
    out += ["## Contributors\n", "Tasks authored, counting each author of a task with several.\n",
            "| Contributor | Tasks |", "|---|---|"]
    out += [f"| {_cell(a)} | {n} |" for a, n in sorted(who.items(), key=lambda kv: (-kv[1], kv[0].lower()))]
    return "\n".join(out) + "\n"


def index_cmd():
    p = REPO / "tasks" / "README.md"
    new = index_text()
    old = p.read_text() if p.is_file() else ""
    if new == old:
        print("tasks/README.md is up to date")
    else:
        p.write_text(new)
        print("wrote tasks/README.md: commit it")

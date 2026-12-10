#!/usr/bin/env bash
# Check a tool design with the same printer the tool station uses (CPU only; free: it is not one of
# the episode's prints).
#   ./print_check.sh designs/<name>
# Writes designs/<name>/printer_report/ (report.json, render.png, part STL files) and prints the verdict.
set -u
D="${1:?usage: ./print_check.sh designs/<name>}"
PY=${ROBODIY_PRINTER_PY:-/opt/robodiy/printer-venv/bin/python}
PRINTER=${ROBODIY_PRINTER:-/opt/robodiy/printer/printer.py}
OUT="$D/printer_report"; rm -rf "$OUT"
"$PY" "$PRINTER" check "$D" --out "$OUT" 2>/dev/null | tail -1
"$PY" - "$OUT/report.json" <<'PYEOF'
import json, sys
try:
    r = json.load(open(sys.argv[1]))
except Exception as e:
    print("ERROR: no printer report:", e); sys.exit(1)
if r.get("error"):
    print("ERROR:", r["error"])
for k, v in r.get("checks", {}).items():
    print(("PASS " if v.get("ok") else "FAIL ") + k + ": " + json.dumps({kk: vv for kk, vv in v.items() if kk != "ok"})[:220])
print("properties:", json.dumps(r.get("properties", {}))[:600])
print("collision:", json.dumps(r.get("collision", {})))
print("printable" if r.get("ok") else "NOT printable")
PYEOF
echo "render: $OUT/render.png"

#!/usr/bin/env python3
"""Fork default_planner/ into my_planner/tfog_*.{cpp,h} (DESIGN_v7.1).

Mechanical transform. WARNING: tfog_flow.cpp now carries v7.1
mods (parallel frank_wolfe) — rerunning OVERWRITES them; diff first.

Original notes (idempotent overwrite):
  - file X.ext -> my_planner/tfog_X.ext (flat: CMake/farm globs are flat)
  - namespace DefaultPlanner -> TFOG (fully separate global state)
  - #include "X.h" -> "tfog_X.h" for default_planner-local headers
  - skips default_executor / scheduler (not in the planner call path)
The fork is OURS to modify; default_planner/ stays untouched (protected).
"""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "default_planner"
DST = ROOT / "my_planner"
SKIP = {"default_executor.cpp", "default_executor.h",
        "scheduler.cpp", "scheduler.h"}

local_headers = {p.name for p in SRC.glob("*.h")}
count = 0
for p in sorted(SRC.iterdir()):
    if p.suffix not in (".cpp", ".h") or p.name in SKIP:
        continue
    text = p.read_text()
    text = text.replace("namespace DefaultPlanner", "namespace TFOG")
    text = text.replace("DefaultPlanner::", "TFOG::")
    def fix_inc(m):
        name = m.group(1)
        if name in local_headers and name.rsplit("/", 1)[-1] not in SKIP:
            return f'#include "tfog_{name}"'
        return m.group(0)
    text = re.sub(r'#include\s+"([^"]+)"', fix_inc, text)
    # include guards collide with the originals (e.g. #ifndef PLANNER) —
    # the second include would be silently skipped. Prefix them.
    text = re.sub(r'#ifndef (\w+)\n#define \1\b',
                  r'#ifndef TFOG_\1\n#define TFOG_\1', text)
    out = DST / f"tfog_{p.name}"
    out.write_text(f"// FORK of default_planner/{p.name} (utils/fork_tfog.py)"
                   f" — namespace TFOG, ours to modify.\n" + text)
    count += 1
print(f"forked {count} files into my_planner/tfog_*")

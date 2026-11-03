#!/usr/bin/env python3
"""Quick baseline comparison between custom and default solvers."""

import subprocess, json, os, sys, time

ROOT = os.path.dirname(os.path.abspath(__file__))
CUSTOM_BIN = os.path.join(ROOT, "build", "lifelong")
DEFAULT_BIN = os.path.join(ROOT, "build", "lifelong_default")
OUT_DIR = os.path.join(ROOT, "bench_results")
PROBLEMS_DIR = os.path.join(ROOT, "example_problems")

PROBLEMS = [
    ("random-400", "random.domain/random-example_400.json", 200),
    ("room-150", "room.domain/room-example_150.json", 200),
    ("maze-40", "maze.domain/maze-example_40.json", 200),
    ("city-600", "city.domain/bos-example_600.json", 500),
    ("game-1800", "game.domain/orz-example_1800.json", 500),
    ("iron-50", "iron_harvest.domain/orz-example_50.json", 200),
]

# Also add any generated instances
GENERATED_DIR = os.path.join(ROOT, "generated_instances")
EXTRA_PROBLEMS = []
if os.path.exists(GENERATED_DIR):
    for json_file in sorted(
        os.popen(
            f"find {GENERATED_DIR} -name '*.json' -not -path '*/maps/*' -not -path '*/agents/*' -not -path '*/tasks/*'"
        )
        .read()
        .strip()
        .split("\n")
    ):
        if not json_file:
            continue
        try:
            d = json.load(open(json_file))
            agents = d.get("teamSize", 0)
            stime = d.get("simulationTime", 0)
            if agents > 0 and agents <= 2000 and stime > 0:
                name = os.path.basename(json_file).replace(".json", "")
                sim = min(stime, 500)
                EXTRA_PROBLEMS.append((name, json_file, sim))
        except:
            pass

ALL = PROBLEMS + EXTRA_PROBLEMS

os.makedirs(OUT_DIR, exist_ok=True)

RUN_HUGE = False
if "--huge" in sys.argv:
    RUN_HUGE = True
    ALL.append(("city-3000", "city.domain/bos-example_600.json", 1000))
    ALL.append(("game-5000", "game.domain/orz-example_1800.json", 1000))


def run(binary, name, json_path, sim_time, label):
    out_file = os.path.join(OUT_DIR, f"{label}_{name}.json")
    cmd = [
        binary,
        "-i",
        os.path.join(PROBLEMS_DIR, json_path)
        if not os.path.isabs(json_path)
        else json_path,
        "-o",
        out_file,
        "--simulationTime",
        str(sim_time),
    ]
    start = time.time()
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=max(120, int(sim_time * 0.6 + 60)),
        )
        elapsed = time.time() - start
    except subprocess.TimeoutExpired:
        return {"name": name, "status": "TIMEOUT", "tasks": -1, "pe": -1, "elapsed": -1}

    if proc.returncode != 0 or not os.path.exists(out_file):
        return {
            "name": name,
            "status": "CRASH",
            "tasks": -1,
            "pe": -1,
            "elapsed": round(elapsed, 1),
        }

    with open(out_file) as f:
        d = json.load(f)
    return {
        "name": name,
        "status": "OK",
        "tasks": d.get("numTaskFinished", 0),
        "pe": d.get("numPlannerErrors", 0),
        "se": d.get("numScheduleErrors", 0),
        "to": d.get("numEntryTimeouts", 0),
        "makespan": d.get("makespan", 0),
        "elapsed": round(elapsed, 1),
    }


# Run both
custom_results = []
default_results = []

print(f"{'=' * 80}")
print(f"  BASELINE COMPARISON: Custom (LaCAM+ePIBT) vs Default (TF-PIBT+TrajLNS)")
print(f"{'=' * 80}")
print(f"  {len(ALL)} instances")
print()

for name, jpath, stime in ALL:
    print(f"  {name} ({stime}t)...", end=" ", flush=True)
    cr = run(CUSTOM_BIN, name, jpath, stime, "custom")
    dr = run(DEFAULT_BIN, name, jpath, stime, "default")
    print(f"Custom={cr.get('tasks', '?')} Default={dr.get('tasks', '?')}")
    custom_results.append(cr)
    default_results.append(dr)

# Print comparison
print(f"\n{'=' * 80}")
print(
    f"{'Instance':<25} {'Agents':<7} {'SimTime':<8} {'Custom':<8} {'Default':<8} {'Diff':<8} {'C-PE':<6} {'D-PE':<6}"
)
print(f"{'-' * 80}")

ct, dt, cpe, dpe = 0, 0, 0, 0
for i, (name, _, stime) in enumerate(ALL):
    cr = custom_results[i]
    dr = default_results[i]
    tasks_c = cr.get("tasks", -1) if cr["status"] == "OK" else "?"
    tasks_d = dr.get("tasks", -1) if dr["status"] == "OK" else "?"

    diff = ""
    if (
        isinstance(tasks_c, int)
        and isinstance(tasks_d, int)
        and tasks_c >= 0
        and tasks_d >= 0
    ):
        diff = f"{tasks_c - tasks_d:+d}"
        ct += tasks_c
        dt += tasks_d
    cpe += cr.get("pe", 0) if isinstance(cr.get("pe"), int) else 0
    dpe += dr.get("pe", 0) if isinstance(dr.get("pe"), int) else 0

    marker = ""
    if isinstance(tasks_c, int) and isinstance(tasks_d, int) and tasks_c > tasks_d:
        marker = " <-- CUSTOM"
    elif isinstance(tasks_c, int) and isinstance(tasks_d, int) and tasks_d > tasks_c:
        marker = " <-- DEFAULT"

    print(
        f"{name:<25} {'?':<7} {stime:<8} {str(tasks_c):<8} {str(tasks_d):<8} {diff:<8} {str(cr.get('pe', '?')):<6} {str(dr.get('pe', '?')):<6}{marker}"
    )

print(f"{'-' * 80}")
print(f"{'TOTAL':<25} {'':<7} {'':<8} {ct:<8} {dt:<8} {(ct - dt):<8} {cpe:<6} {dpe:<6}")

if ct > dt:
    pct = (ct / dt - 1) * 100 if dt > 0 else float("inf")
    print(f"\n  Custom WINS by {ct - dt} tasks (+{pct:.0f}%)")
elif dt > ct:
    pct = (dt / ct - 1) * 100 if ct > 0 else float("inf")
    print(f"\n  Default WINS by {dt - ct} tasks (+{pct:.0f}%)")
else:
    print(f"\n  TIE at {ct} tasks each")

# Save
with open(os.path.join(OUT_DIR, "baseline_comparison.json"), "w") as f:
    json.dump(
        {
            "custom": custom_results,
            "default": default_results,
            "totals": {"custom": ct, "default": dt},
        },
        f,
        indent=2,
    )
print(f"\nSaved to {OUT_DIR}/baseline_comparison.json")

#!/usr/bin/env python3
"""Прорядить out_*.json по агентам для viewer.html (для ЭКСТРЕМАЛЬНЫХ прогонов).

viewer.html теперь хранит состояние в компактных typed-массивах (~9 B на
agent×tick), поэтому orz (4000×10000 = 40M ≈ 360 MB) грузится штатно без OOM —
прореживать его НЕ нужно. Этот скрипт нужен лишь для прогонов, превышающих
байтовый бюджет вьюера (~1.6 GB typed-памяти); тогда оставляем страйд-выборку
каждого N-го агента (пространственно равномерную) — heatmap-паттерн (visit/wait)
сохраняется, объём падает в N раз.

Прорежаются ТОЛЬКО per-agent поля (start, actualPaths, plannerPaths,
actualSchedule, plannerSchedule); tasks/events/makespan/actionModel — как есть
(taskID глобальны). Для heatmap этого достаточно.

Usage:
  python3 scripts/downsample_run.py IN.json OUT.json --keep 1000
  python3 scripts/downsample_run.py IN.json OUT.json --stride 4
"""
import argparse
import json
from pathlib import Path

PER_AGENT_FIELDS = [
    "start", "actualPaths", "plannerPaths",
    "actualSchedule", "plannerSchedule",
]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("inp", type=Path)
    ap.add_argument("out", type=Path)
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--keep", type=int, default=None,
                   help="сколько агентов оставить (страйд подбирается)")
    g.add_argument("--stride", type=int, default=None,
                   help="оставить каждого N-го агента")
    args = ap.parse_args()

    data = json.loads(args.inp.read_text(encoding="utf-8"))
    team = int(data.get("teamSize", 0))
    if team <= 0:
        raise SystemExit("teamSize отсутствует/0")

    if args.stride:
        stride = max(1, args.stride)
    else:
        keep = args.keep or 1000
        stride = max(1, round(team / keep))
    kept = list(range(0, team, stride))

    for f in PER_AGENT_FIELDS:
        arr = data.get(f)
        if isinstance(arr, list) and len(arr) == team:
            data[f] = [arr[i] for i in kept]
    data["teamSize"] = len(kept)
    data["_downsampled_from"] = team
    data["_downsample_stride"] = stride

    args.out.write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
    in_mb = args.inp.stat().st_size / 1048576
    out_mb = args.out.stat().st_size / 1048576
    print(f"{args.inp.name}: {team} → {len(kept)} агентов (страйд {stride}), "
          f"{in_mb:.0f}MB → {out_mb:.0f}MB → {args.out}")


if __name__ == "__main__":
    main()

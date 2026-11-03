#!/usr/bin/env python3
"""Разбор benchmark_results.csv кампании planning-39.

Всегда РАЗДЕЛЯЕТ бездействие на:
  delay%        = executor.active.agents_in_delay_avg   (форсит симулятор, pDelay сидирован)
  planned-wait% = planner.active.planned_wait_share      (планер САМ решил ждать)
  dead%         = motion.dead_tick_fraction              (доля тиков без смены клетки: rot+wait)
Иначе «W%» из action-mix маскирует, планер тупит или симулятор задержал (урок simple-1:
delay 3.3% идентичен, а planned-wait 9%→56% — вот что взлетает в op_type_neutral).

Usage:
  python3 analyze.py <benchmark_results.csv> [group_col_substr]
    group_col_substr — подстрока config-колонки для env-sweep A/B (напр. 'terminal_facing',
    'op_type_neutral', 'leading_rotate', 'momentum', 'solve_passes'). Без неё — один конфиг.

Примеры:
  python3 analyze.py logs/benchmark_results.csv terminal_facing
  python3 analyze.py bench_results/.../06_terminal_facing_sweep/benchmark_results.csv terminal_facing
"""
import csv
import re
import sys

FAMS = ["simple", "tunnel", "maze", "room", "rand", "fulfill", "bos", "orz", "iron"]


def fam(scenario):
    match = re.match(r"[a-z]+", scenario)
    return match.group(0) if match else scenario


def num(row, key):
    try:
        return float(row[key])
    except (KeyError, ValueError, TypeError):
        return 0.0


def cell_shares(row):
    forward = num(row, "F")
    rotate = num(row, "R") + num(row, "C")
    wait = num(row, "w")
    total_actions = forward + rotate + wait
    if total_actions <= 0:
        total_actions = 1.0
    # agents_in_delay_avg — это СРЕДНЕЕ ЧИСЛО агентов в delay (не доля), поэтому
    # нормируем на размер флота, чтобы получить delay% (для 1 агента ÷1 = без изменений).
    agents = num(row, "agents num")
    if agents <= 0:
        agents = 1.0
    return {
        "finished": int(num(row, "finished tasks")),
        "F": forward / total_actions * 100,
        "rot": rotate / total_actions * 100,
        "W": wait / total_actions * 100,
        "delay": num(row, "executor.active.agents_in_delay_avg") / agents * 100,
        "planW": num(row, "planner.active.planned_wait_share") * 100,
        "dead": num(row, "motion.dead_tick_fraction") * 100,
    }


def sort_key(scenario):
    match = re.search(r"(\d+)$", scenario)
    return (0, int(match.group(1))) if match else (1, scenario)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    path = sys.argv[1]
    group_substr = sys.argv[2] if len(sys.argv) > 2 else None
    rows = list(csv.DictReader(open(path)))
    if not rows:
        print("empty csv")
        return

    group_col = None
    if group_substr:
        matches = [c for c in rows[0] if group_substr in c and c.startswith("config")]
        if matches:
            group_col = matches[0]
        else:
            print(f"warn: config-колонка с '{group_substr}' не найдена — единый конфиг")

    def group_key(value):
        return float(value) if value not in ("", None) else float("inf")

    groups = sorted({r[group_col] for r in rows}, key=group_key) if group_col else [None]
    by = {}
    for r in rows:
        g = r[group_col] if group_col else None
        by.setdefault(r["scenario"], {})[g] = r

    baseline = groups[0]
    hdr = "test        " + " | ".join(
        f"{('g='+str(g)) if g is not None else 'val':>34}" for g in groups
    )
    print(hdr)
    print("-" * len(hdr))
    fam_totals = {g: {} for g in groups}
    for scenario in sorted(by, key=sort_key):
        parts = []
        for g in groups:
            r = by[scenario].get(g)
            if not r:
                parts.append(" " * 34)
                continue
            s = cell_shares(r)
            fam_totals[g].setdefault(fam(scenario), 0)
            fam_totals[g][fam(scenario)] += s["finished"]
            parts.append(
                f"{s['finished']:5d} F{s['F']:2.0f} r{s['rot']:2.0f} "
                f"dly{s['delay']:3.0f} plW{s['planW']:2.0f} dd{s['dead']:2.0f}"
            )
        print(f"{scenario:11s} " + " | ".join(parts))

    print("\n=== per map-type Σ finished" + (f" (Δ% vs g={baseline})" if group_col else "") + " ===")
    present = [f for f in FAMS if any(f in fam_totals[g] for g in groups)]
    for f in present:
        cells = []
        base_val = fam_totals[baseline].get(f, 0)
        for g in groups:
            v = fam_totals[g].get(f, 0)
            if group_col and base_val:
                cells.append(f"{('g='+str(g))}={v}({(v-base_val)/base_val*100:+.1f}%)")
            else:
                cells.append(str(v))
        print(f"  {f:8s}: " + "  ".join(cells))

    print("\nЛегенда: F/r=forward/rotate action%, dly=delay% (симулятор), "
          "plW=planned-wait% (планер сам), dd=dead-tick%.")


if __name__ == "__main__":
    main()

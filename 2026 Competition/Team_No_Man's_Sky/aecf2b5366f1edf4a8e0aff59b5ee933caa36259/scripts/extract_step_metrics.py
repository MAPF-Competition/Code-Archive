#!/usr/bin/env python3
"""Вытащить ВСЕ per-boundary stepPlanner-метрики из out.json в компактный CSV.

Зачем: out.json огромный (200-400MB), а нужны только per-boundary серии (несколько
KB). Сохраняем их отдельно, чтобы потом достать ЛЮБУЮ метрику / построить траекторию /
визуализировать — не завися от того, что benchmark.py затрёт logs/out/ следующим прогоном.
(Правило: при каждом тесте сохранять все логи в отдельную папку — memory feedback_save_all_bench_logs.)

Извлекает per-boundary: tick, used_async, sync_consume_ms, budget_ms, avg_staged_size,
agents_empty_staged, predict_compared, pred_pos_miss, pred_dir_miss, pred_node_miss,
pred_manhattan_sum, pred_manhattan_max, async_solve_ms, predict_states_ms.

Usage:
  python3 scripts/extract_step_metrics.py IN_out.json OUT_metrics.csv
  python3 scripts/extract_step_metrics.py IN_out.json           # summary в stdout, без CSV
"""
import re
import sys

FIELDS = [
    "tick", "used_async", "sync_consume_ms", "budget_ms", "avg_staged_size",
    "agents_empty_staged", "predict_compared", "pred_pos_miss", "pred_dir_miss",
    "pred_node_miss", "pred_manhattan_sum", "pred_manhattan_max", "async_solve_ms",
    "predict_states_ms",
]


def extract(path):
    text = open(path).read()
    cols = {}
    for field in FIELDS:
        if field == "used_async":
            cols[field] = re.findall(r'"used_async":\s*(true|false)', text)
        elif field == "avg_staged_size":
            cols[field] = re.findall(r'"avg_staged_size":\s*([\d.]+)', text)
        else:
            cols[field] = re.findall(r'"%s":\s*(-?\d+)' % field, text)
    length = min((len(v) for v in cols.values()), default=0)
    rows = []
    for i in range(length):
        rows.append([cols[f][i] for f in FIELDS])
    return rows


def summarize(rows, skip_warmup=20):
    def num(x):
        try:
            return float(x)
        except ValueError:
            return 0.0
    body = rows[skip_warmup:]
    compared = [num(r[6]) for r in body]
    def pct(col):
        vals = [100.0 * num(r[col]) / num(r[6]) for r in body if num(r[6]) > 0]
        return sum(vals) / len(vals) if vals else 0.0
    def mh_avg():
        vals = [num(r[10]) / num(r[6]) for r in body if num(r[6]) > 0]
        return sum(vals) / len(vals) if vals else 0.0
    block = [num(r[2]) for r in body]
    return {
        "pos_pct": pct(7), "dir_pct": pct(8), "node_pct": pct(9),
        "manhattan_avg": mh_avg(),
        "block_ms_avg": sum(block) / len(block) if block else 0.0,
    }


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    rows = extract(sys.argv[1])
    if len(sys.argv) >= 3:
        with open(sys.argv[2], "w") as out:
            out.write(",".join(FIELDS) + "\n")
            for r in rows:
                out.write(",".join(r) + "\n")
    s = summarize(rows)
    print("boundaries=%d pos=%.1f%% dir=%.1f%% node=%.1f%% mh=%.3f block=%.0fms" % (
        len(rows), s["pos_pct"], s["dir_pct"], s["node_pct"],
        s["manhattan_avg"], s["block_ms_avg"]))


if __name__ == "__main__":
    main()

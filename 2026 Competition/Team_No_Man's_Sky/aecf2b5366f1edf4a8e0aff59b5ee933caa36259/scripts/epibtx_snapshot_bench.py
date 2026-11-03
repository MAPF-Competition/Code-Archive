#!/usr/bin/env python3
"""EPIBTX snapshot bench — компиляция + генерация снимков + replay-тест + таблица.

Оффлайн-цикл стенда EPIBTX (см. solution/readme/tooling/epibtx_replay.md):

  1. компилирует `lifelong` и `epibtx_replay`;
  2. (при --regen или если снимков нет) гоняет симуляцию в STEP-режиме на каждом
     сценарии выбранных групп, HM-only, дампит снимок каждые ~EVERY тиков. На
     сценарий пишется ОДИН env.json (map/gg/config — статика) + snap_t<tick>.json
     (robots) — всё gzip-сжатое;
  3. реплеит каждый сценарий ОДНИМ процессом `epibtx_replay --dir` (Graph+HM
     строятся один раз, дальше все тики переиспользуют), замеряя score и solve;
  4. печатает таблицу по каждому тесту и складывает per-snapshot CSV + summary в logs/.

Группы (--scenario):
  simple  = simple_1..8                        (3x3)
  tunnel   = tunnel_2,4,8,10..28                (5x8)
  dense   = maze-A, room-A, rand-A             (32x32 / 64x64 / 64x64)
  fulfill = fulfill-A (10000 аг.), fulfill-B (5000 аг.)  (warehouse 140x500; opt-in)
default --scenario = simple tunnel dense (fulfill крупный — указывать явно).

Запуск (из корня репозитория):
  python3 scripts/epibtx_snapshot_bench.py                       # simple tunnel dense
  python3 scripts/epibtx_snapshot_bench.py --scenario fulfill --parallel 8
  python3 scripts/epibtx_snapshot_bench.py --lns-budgets 10 50 200 --parallel 8

Параллелизм: --parallel N — сколько тиков решать одновременно (thread-pool по
тикам, HM строится один раз и переиспользуется); --threads N — worker-потоки
ВНУТРИ планера на один тик (только PEPIBTX_LNS2). Итог = parallel × threads
(держи ≤ числа ядер; replay предупредит про oversubscription).
"""

import argparse
import csv
import gzip
import os
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
# Каталог сборки переопределяется env EPIBTX_BENCH_BUILD (для серверного прогона —
# отдельный каталог, чтобы не трогать чужой build/ на shared-хосте).
BUILD_NAME = os.environ.get("EPIBTX_BENCH_BUILD", "build")
BUILD_DIR = REPO_ROOT / BUILD_NAME
SNAP_ROOT = REPO_ROOT / "agents_snapshots"
# Симуляторный -o (траектории) — побочный продукт генерации, для стенда не нужен.
# Пишем ВНЕ logs/, чтобы серверный pull (зеркалит только logs/) не тянул сотни МБ.
SIM_OUT_DIR = REPO_ROOT / ".snap_sim_out"
LIFELONG = BUILD_DIR / "lifelong"
REPLAY = BUILD_DIR / "epibtx_replay"

# Группа (бенч) → список сценариев.
#   fulfill — КРУПНЫЕ warehouse-карты (10000/5000 агентов): opt-in (не в default),
#             генерация и replay тяжёлые → снижай --parallel (память на тик).
GROUP_SCENARIOS = {
    "simple": [f"example_problems/simple.domain/simple_{n}.json" for n in range(1, 9)],
    "tunnel": [f"example_problems/tunnel.domain/tunnel_{n}.json"
              for n in (2, 4, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28)],
    "dense": [
        "example_problems/maze.domain/maze-A.json",
        "example_problems/maze.domain/maze-B.json",
        "example_problems/room.domain/room-A.json",
        "example_problems/room.domain/room-B.json",
        "example_problems/random64.domain/rand-A.json",
        "example_problems/random64.domain/rand-B.json",
        "example_problems/random64.domain/rand-C.json",
        "example_problems/random64.domain/rand-D.json",
    ],
    "fulfill": [
        "example_problems/warehouse.domain/fulfill-A.json",
        "example_problems/warehouse.domain/fulfill-B.json",
    ],
}

# default --scenario: лёгкие группы. fulfill — только по явному запросу.
DEFAULT_GROUPS = ["simple", "tunnel", "dense"]

# HM-only пайплайн: кросс-тиковые слои выключены и при дампе, и при replay.
HM_ONLY_ENV = {
    "LORR_EPIBTX_DIJKSTRA_LAMBDA": "0",
    "LORR_EPIBTX_STUCK_LAMBDA": "0",
    "LORR_EPIBTX_OP_INHERIT": "0",
}


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def run(cmd, log_path=None, extra_env=None, cwd=REPO_ROOT):
    """Запускает команду; stdout+stderr → файл (если задан), возвращает (code, text)."""
    env = dict(os.environ)
    if extra_env:
        env.update(extra_env)
    proc = subprocess.run(
        cmd, cwd=str(cwd), env=env,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    if log_path is not None:
        Path(log_path).write_text(proc.stdout)
    return proc.returncode, proc.stdout


def stem(scenario):
    return Path(scenario).stem


def snap_dir_for(group, scenario):
    return SNAP_ROOT / group / stem(scenario)


def compile_targets(log_dir, jobs):
    log(f"Компиляция lifelong + epibtx_replay (make -j{jobs}) …")
    code, _ = run(["cmake", "-B", BUILD_NAME, "./",
                   "-DCMAKE_BUILD_TYPE=Release", "-DENABLE_ASSERT=ON"],
                  log_path=log_dir / "cmake.log")
    if code != 0:
        log(f"  cmake FAILED (см. {log_dir/'cmake.log'})")
        return False
    code, _ = run(["make", "-C", BUILD_NAME, f"-j{jobs}", "lifelong", "epibtx_replay"],
                  log_path=log_dir / "compile.log")
    if code != 0:
        log(f"  make FAILED (см. {log_dir/'compile.log'})")
        return False
    log("  OK")
    return True


def snapshot_files(snap_dir):
    files = list(snap_dir.glob("snap_t*.json")) + list(snap_dir.glob("snap_t*.json.gz"))

    def tick_of(path):
        try:
            return int(path.name.split("snap_t")[1].split(".")[0])
        except (IndexError, ValueError):
            return 0

    return sorted(files, key=tick_of)


def generate(group, scenario, steps, every, snap_max, log_dir):
    snap_dir = snap_dir_for(group, scenario)
    if snap_dir.exists():
        shutil.rmtree(snap_dir)
    snap_dir.mkdir(parents=True, exist_ok=True)
    log(f"Генерация [{group}/{stem(scenario)}] (STEP, -s {steps}, каждые ~{every} тиков) …")
    env = dict(HM_ONLY_ENV)
    env.update({
        "LORR_PLANNER": "EPIBTX",
        "LORR_PLANNER_MODE": "STEP",
        "LORR_EPIBTX_SNAPSHOT_DUMP": "1",
        "LORR_EPIBTX_SNAPSHOT_DIR": str(snap_dir),
        "LORR_EPIBTX_SNAPSHOT_EVERY": str(every),
        "LORR_EPIBTX_SNAPSHOT_MAX": str(snap_max),
    })
    SIM_OUT_DIR.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    code, out = run([str(LIFELONG), "-i", scenario,
                     "-o", str(SIM_OUT_DIR / f"sim_{group}_{stem(scenario)}_out.json"),
                     "-s", str(steps)], extra_env=env)
    # LoRR сыплет per-tick спам — на fulfill (10000 агентов) gen-лог раздувается
    # до сотен МБ. В лог пишем по WHITELIST (config / Operations / снапшот-дампы /
    # ошибки) + хвост, чтобы он был ~КБ независимо от числа агентов/тиков.
    keep = ("[config]", "Operations:", "[epibtx_snapshot]", "Preprocess",
            "error", "Error", "ERROR", "rror:", "Assert", "ASSERT", "assert",
            "FAIL", "Fail", "Warning", "warning", "terminate", "what()", "abort")
    kept = [ln for ln in out.splitlines() if any(m in ln for m in keep)]
    tail = out.splitlines()[-30:]
    gen_log = "\n".join(kept + ["--- tail ---"] + tail)
    (log_dir / f"gen_{group}_{stem(scenario)}.log").write_text(gen_log + "\n")
    # env.json (map/gg, для warehouse ~3 МБ) + snap_t*.json → gzip (commit/pull компактно).
    raw = list(snap_dir.glob("env.json")) + list(snap_dir.glob("snap_t*.json"))
    for f in raw:
        with open(f, "rb") as src, gzip.open(f"{f}.gz", "wb", compresslevel=9) as dst:
            shutil.copyfileobj(src, dst)
        f.unlink()
    n = len(list(snap_dir.glob("snap_t*.json.gz")))
    dt = time.perf_counter() - started
    tag = "OK" if code == 0 else f"код {code}"
    log(f"  {tag}: {n} снимков (gz) за {dt:.1f}s → {snap_dir}")
    return n


def ensure_snapshots(group, scenario, args, log_dir):
    have = snapshot_files(snap_dir_for(group, scenario))
    if args.regen or not have:
        generate(group, scenario, args.steps, args.every, args.steps // args.every + 20, log_dir)
        return bool(snapshot_files(snap_dir_for(group, scenario)))
    log(f"Снимки [{group}/{stem(scenario)}] уже есть ({len(have)}) — reuse")
    return True


def decompress_dir(snap_dir):
    """env.json(.gz) + snap_t*.json(.gz) → временный каталог plain .json для batch-replay."""
    tmp = tempfile.mkdtemp(prefix="epibtx_replay_")
    for f in list(snap_dir.glob("env.json*")) + list(snap_dir.glob("snap_t*.json*")):
        if f.suffix == ".gz":
            with gzip.open(f, "rb") as src, open(Path(tmp) / f.stem, "wb") as dst:
                shutil.copyfileobj(src, dst)
        elif f.suffix == ".json":
            shutil.copy(f, Path(tmp) / f.name)
    return tmp


# Доп-колонки throughput-метрик (epibtx_replay при LORR_EPIBTX_REPLAY_METRICS=1).
# Порядок ДОЛЖЕН совпадать с печатью в tools/epibtx_replay.cpp (см. METRIC_SPEC.md §2.3).
METRIC_COLS = [
    "old_score", "motion_ratio_free", "free_cnt", "forward_commit_ratio",
    "path_progress_forward", "path_progress_forward_mean", "goal_arrival_count",
    "goal_arrival_credit", "unproductive_wait_share", "proximity_weighted_progress",
    "spin_share",
]


def parse_replay(line):
    f = line.split("\t")
    # tick agents map_type ref_planner replay_planner ref_score replay_score rel_diff solve_ms
    row = {
        "tick": int(f[1]), "agents": int(f[2]), "map_type": f[3],
        "ref_planner": f[4], "replay_planner": f[5],
        "ref_score": float(f[6]), "replay_score": float(f[7]),
        "rel_diff_pct": float(f[8]), "solve_ms": float(f[9]),
    }
    # Расширенная строка (LORR_EPIBTX_REPLAY_METRICS=1): base 10 полей + METRIC_COLS.
    if len(f) >= 10 + len(METRIC_COLS):
        for i, col in enumerate(METRIC_COLS):
            try:
                row[col] = float(f[10 + i])
            except ValueError:
                row[col] = float("nan")
    return row


def replay_batch(temp_dir, planner, budget_ms, threads, parallel):
    cmd = [str(REPLAY), "--dir", temp_dir, "--planner", planner, "--quiet"]
    if budget_ms is not None:
        cmd += ["--budget-ms", str(budget_ms)]
    if threads is not None:
        cmd += ["--threads", str(threads)]
    if parallel and parallel > 1:
        cmd += ["--parallel", str(parallel)]
    proc = subprocess.run(cmd, cwd=str(REPO_ROOT),
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    # Surface PEPIBTX_LNS2 verify diagnostics (LORR_PEPIBTX_LNS2_VERIFY) и ALNS
    # op-статистику (LORR_EPIBTX_REPLAY_MT_STATS) — иначе stderr глушится.
    # No-op когда обе off (таких строк нет).
    for ln in (proc.stderr or "").splitlines():
        if "verify:" in ln:
            print(f"  [mt-verify] {ln}", flush=True)
        elif ln.startswith("MT_STATS") or ln.startswith("MT_OP"):
            print(f"  [{planner}] {ln}", flush=True)
    rows = [parse_replay(ln) for ln in proc.stdout.splitlines() if ln.startswith("REPLAY\t")]
    rows.sort(key=lambda r: r["tick"])
    return rows


def process_scenario(group, scenario, configs, threads, parallel, log_dir):
    """Распаковывает сценарий один раз и реплеит его всеми конфигами. → {label: rows}."""
    snap_dir = snap_dir_for(group, scenario)
    temp = decompress_dir(snap_dir)
    out = {}
    try:
        for planner, budget, label in configs:
            rows = replay_batch(temp, planner, budget, threads, parallel)
            csv_path = log_dir / f"replay_{group}_{stem(scenario)}_{label}.csv"
            with open(csv_path, "w", newline="") as fh:
                writer = csv.DictWriter(fh, fieldnames=[
                    "tick", "agents", "map_type", "ref_planner", "replay_planner",
                    "ref_score", "replay_score", "rel_diff_pct", "solve_ms"] + METRIC_COLS,
                    extrasaction="ignore")
                writer.writeheader()
                writer.writerows(rows)
            out[label] = rows
    finally:
        shutil.rmtree(temp, ignore_errors=True)
    log(f"  Replay [{group}/{stem(scenario)}] готов "
        f"({', '.join(f'{lab}:{len(r)}' for lab, r in out.items())})")
    return out


def run_replays(work, configs, threads, parallel, log_dir):
    """work = [(group, scenario)] → {(group, scenario): {label: rows}}. Сценарии — серийно,
    параллелизм внутри сценария — на уровне тиков (--parallel в epibtx_replay)."""
    results = {}
    for g, s in work:
        results[(g, s)] = process_scenario(g, s, configs, threads, parallel, log_dir)
    return results


def summarize(group, scenario, rows):
    base = {"group": group, "scenario": stem(scenario), "n": len(rows)}
    if not rows:
        return base
    same = [r for r in rows if r["replay_planner"] == r["ref_planner"]]
    exact = [r for r in same
             if abs(r["replay_score"] - r["ref_score"]) <= 1e-6 * max(1.0, abs(r["ref_score"]))]
    solve = [r["solve_ms"] for r in rows]
    base.update({
        "agents": rows[0]["agents"],
        "map_type": rows[0]["map_type"],
        "avg_ref_score": statistics.mean(r["ref_score"] for r in rows),
        "avg_replay_score": statistics.mean(r["replay_score"] for r in rows),
        "exact": f"{len(exact)}/{len(same)}" if same else "n/a",
        "avg_solve_ms": statistics.mean(solve),
        "max_solve_ms": max(solve),
        "total_solve_ms": sum(solve),
    })
    return base


def print_table(summaries, planner, out_path):
    header = (f"{'group':<7} {'scenario':<14} {'map':<8} {'agents':>6} {'snaps':>6} "
              f"{'avg_ref':>12} {'avg_replay':>12} {'exact':>9} {'avg_ms':>8} {'max_ms':>8}")
    lines = ["", f"=== EPIBTX snapshot bench — replay planner: {planner} ===", header, "-" * len(header)]
    for s in summaries:
        if s["n"] == 0:
            lines.append(f"{s['group']:<7} {s['scenario']:<14} {'(нет снимков)'}")
            continue
        lines.append(
            f"{s['group']:<7} {s['scenario']:<14} {s['map_type']:<8} {s['agents']:>6} "
            f"{s['n']:>6} {s['avg_ref_score']:>12.2f} {s['avg_replay_score']:>12.2f} "
            f"{s['exact']:>9} {s['avg_solve_ms']:>8.3f} {s['max_solve_ms']:>8.3f}")
    valid = [s for s in summaries if s["n"]]
    if valid:
        lines.append("-" * len(header))
        lines.append(f"ИТОГО: тестов={len(valid)}, снимков={sum(s['n'] for s in valid)}, "
                     f"суммарное время solve={sum(s['total_solve_ms'] for s in valid):.1f} ms")
        lines.append("exact = снимков, воспроизведённых бит-в-бит vs ref_score "
                     "(N/N при planner=EPIBTX и неизменном коде; <N/N = дельта после правок)")
    text = "\n".join(lines)
    print(text, flush=True)
    Path(out_path).write_text(text + "\n")


def print_compare_table(cells, labels, out_path):
    base_label = labels[0]
    cols = "".join(f"{lab:>12}" for lab in labels)
    header = f"{'group':<7} {'scenario':<14} {'map':<8} {'agents':>6}{cols} {'best Δ%':>9}"
    lines = ["", "=== EPIBTX vs EPIBTX_LNS — avg score по снимкам (выше = лучше) ===", header,
             "-" * len(header)]
    for c in cells:
        if not c["scores"]:
            lines.append(f"{c['group']:<7} {c['scenario']:<14} {'(нет снимков)'}")
            continue
        base = c["scores"].get(base_label)
        vals = "".join(f"{c['scores'].get(lab, float('nan')):>12.1f}" for lab in labels)
        lns_vals = [c["scores"][lab] for lab in labels[1:] if lab in c["scores"]]
        delta = ""
        if base and base != 0 and lns_vals:
            delta = f"{(max(lns_vals) - base) / abs(base) * 100:>+8.1f}%"
        lines.append(f"{c['group']:<7} {c['scenario']:<14} {c['map']:<8} {c['agents']:>6}{vals} {delta:>9}")
    lines.append("-" * len(header))
    lines.append(f"baseline = {base_label} (flagship multi-pass); LNS@N = EPIBTX_LNS, бюджет N ms.")
    lines.append("best Δ% = лучший LNS-бюджет vs EPIBTX. На больших картах малый бюджет может "
                 "быть ХУЖЕ multi-pass (LNS стартует с 1 прохода).")
    text = "\n".join(lines)
    print(text, flush=True)
    Path(out_path).write_text(text + "\n")


def main():
    ap = argparse.ArgumentParser(description="EPIBTX snapshot bench (compile + generate + replay + table)")
    ap.add_argument("--scenario", nargs="+", default=DEFAULT_GROUPS,
                    choices=list(GROUP_SCENARIOS),
                    help="группы карт: simple / tunnel / dense / fulfill "
                         "(default: simple tunnel dense; fulfill — крупный, opt-in)")
    ap.add_argument("--steps", type=int, default=10000, help="тики симуляции на сценарий (default 10000)")
    ap.add_argument("--every", type=int, default=100, help="снимок раз в N тиков (bucket, default 100)")
    ap.add_argument("--planner", default="EPIBTX",
                    choices=["EPIBTX", "EPIBTX_LNS", "PEPIBTX_LNS2", "PEPIBTX_LNS"],
                    help="планер для replay")
    ap.add_argument("--budget-ms", type=int, default=None, help="бюджет replay (для LNS/MT)")
    ap.add_argument("--threads", type=int, default=None,
                    help="worker-потоки планера на тик (только PEPIBTX_LNS2)")
    ap.add_argument("--parallel", type=int, default=1,
                    help="сколько тиков решать одновременно (thread-pool по тикам в replay). "
                         "Итоговая нагрузка = parallel × threads ≤ ядер")
    ap.add_argument("--lns-budgets", type=int, nargs="+", default=None,
                    help="режим сравнения: EPIBTX vs EPIBTX_LNS@каждый бюджет (ms), напр. 10 50 200")
    ap.add_argument("--regen", action="store_true", help="перегенерировать снимки (иначе reuse)")
    ap.add_argument("--gen-only", action="store_true",
                    help="только сгенерировать снимки (gz), без replay/сравнения")
    ap.add_argument("--no-compile", action="store_true", help="пропустить компиляцию")
    ap.add_argument("--env", action="append", default=[], metavar="KEY=VAL",
                    help="env-переменная для replay (повторяемая), "
                         "напр. --env LORR_LNS_DESTROY_ORDER=1")
    ap.add_argument("--metrics", action="store_true",
                    help="печатать throughput-коррелирующие метрики доп-колонками в replay "
                         "(LORR_EPIBTX_REPLAY_METRICS=1); пишутся в per-snapshot CSV")
    args = ap.parse_args()

    for kv in args.env:
        if "=" not in kv:
            log(f"--env: пропускаю '{kv}' (нужен формат KEY=VAL)")
            continue
        key, val = kv.split("=", 1)
        os.environ[key] = val
    if args.env:
        log(f"extra env: {', '.join(args.env)}")
    if args.metrics:
        os.environ["LORR_EPIBTX_REPLAY_METRICS"] = "1"
        log("throughput-метрики ВКЛ (LORR_EPIBTX_REPLAY_METRICS=1) — доп-колонки в CSV")

    stamp = time.strftime("%Y%m%d_%H%M%S")
    log_dir = REPO_ROOT / "logs" / f"epibtx_replay_{stamp}"
    log_dir.mkdir(parents=True, exist_ok=True)
    log(f"Группы: {' '.join(args.scenario)}; логи прогона → {log_dir}")

    # Сборка распараллеливается под бюджет прогона: make -j (parallel × threads),
    # с разумным полом, чтобы дефолтный прогон не собирался в один поток.
    build_jobs = max(8, args.parallel * (args.threads or 1))
    if not args.no_compile:
        if not compile_targets(log_dir, build_jobs):
            sys.exit(1)
    if not LIFELONG.exists() or not REPLAY.exists():
        log("Бинарники не найдены — нужна компиляция (убери --no-compile).")
        sys.exit(1)

    # Генерация (серийно — один тяжёлый lifelong на сценарий).
    work = []
    for group in args.scenario:
        for scenario in GROUP_SCENARIOS[group]:
            if not (REPO_ROOT / scenario).exists():
                log(f"[{group}/{stem(scenario)}] сценарий не найден — пропуск")
                continue
            if ensure_snapshots(group, scenario, args, log_dir):
                work.append((group, scenario))

    if args.gen_only:
        total = sum(len(snapshot_files(snap_dir_for(g, s))) for g, s in work)
        log(f"Готово (gen-only): {total} снимков в {len(work)} сценариях. {log_dir}")
        return

    if args.lns_budgets:
        budgets = sorted(set(args.lns_budgets))
        labels = ["EPIBTX"] + [f"LNS@{b}" for b in budgets]
        configs = [("EPIBTX", None, "EPIBTX")] + [("EPIBTX_LNS", b, f"LNS@{b}") for b in budgets]
        log(f"Сравнение: {', '.join(labels)} (parallel={args.parallel}, threads={args.threads})")
        results = run_replays(work, configs, args.threads, args.parallel, log_dir)
        cells = []
        for group in args.scenario:
            for scenario in GROUP_SCENARIOS[group]:
                res = results.get((group, scenario))
                cell = {"group": group, "scenario": stem(scenario), "scores": {},
                        "map": "?", "agents": 0}
                if res:
                    for label, rows in res.items():
                        if rows:
                            cell["scores"][label] = statistics.mean(r["replay_score"] for r in rows)
                            cell["map"] = rows[0]["map_type"]
                            cell["agents"] = rows[0]["agents"]
                cells.append(cell)
        print_compare_table(cells, labels, log_dir / "compare.txt")
        log(f"Готово. Подробности: {log_dir}")
        return

    configs = [(args.planner, args.budget_ms, args.planner)]
    results = run_replays(work, configs, args.threads, args.parallel, log_dir)
    summaries = []
    for group in args.scenario:
        for scenario in GROUP_SCENARIOS[group]:
            res = results.get((group, scenario))
            rows = res.get(args.planner, []) if res else []
            summaries.append(summarize(group, scenario, rows))
    print_table(summaries, args.planner, log_dir / "summary.txt")
    log(f"Готово. Подробности: {log_dir}")


if __name__ == "__main__":
    main()

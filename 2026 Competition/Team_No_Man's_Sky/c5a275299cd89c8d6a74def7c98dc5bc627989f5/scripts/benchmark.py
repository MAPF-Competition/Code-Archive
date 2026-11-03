#!/usr/bin/env python3
"""
Unified benchmark runner для бинарника ``lifelong``.

Каждое измерение матрицы задаётся флагами; запускается декартово произведение:
scenarios × planners × schedulers × guidances. Внутри — двухфазный пайплайн:
сначала параллельно собираются все ячейки, потом параллельно симулируются.

Валидные значения совпадают с CMake (см. CMakeLists.txt):
  planners:    DEFAULT, PIBT, CAUSAL_PIBT, PIBT_TF,
               EPIBT, EPIBT_LNS, PEPIBT_LNS, EPIBT2, EPIBT2_LNS,
               EPIBT5, EPIBT5_LNS, EPIBT6, EPIBT6_LNS,
               EPIBT7, EPIBT7_LNS, EPIBT8, EPIBT8_LNS,
               EPIBT10, EPIBT10_LNS, EPIBT11, EPIBT11_LNS,
               EPIBT12, EPIBT12_LNS, EPIBT13, EPIBT13_LNS,
               EPIBT14, EPIBT14_LNS, EPIBT15, EPIBT15_LNS,
               EPIBT16, EPIBT16_LNS, EPIBT17, EPIBT17_LNS, EPIBT18, EPIBT19,
               EPIBT20, EPIBT21, EPIBT22, EPIBT23, EPIBT24, EPIBT25, EPIBT26, EPIBT27, EPIBT28, EPIBT29,
               EPIBT30, EPIBT31, EPIBT32, EPIBT33, EPIBT34, EPIBT35, EPIBT36, EPIBT37,
               TFOG_PIBT, TFOG_EPIBT, TFOG_EPIBTX.
               Для EPIBT-family поддерживается NAME(DEPTH) — напр.
               EPIBT(4), EPIBT2(5). DEPTH уезжает как LORR_EPIBT_DEPTH=<N>
               в env бинарника и меняет размер макро-операции. Без (DEPTH)
               берётся --epibt-depth (дефолт 3).
               EPIBT15(depth,lambda,decay) — для EPIBT15/EPIBT15_LNS можно
               передать lambda и decay как третий и четвёртый аргументы.
               Без них берутся defaults из C++ (0.5 / 0.99).
               Пример: EPIBT15(6,1.0,0.95) или EPIBT15_LNS(6,0.3,0.99).
               Параметры уезжают в env LORR_EPIBT15_HM_LAMBDA /
               LORR_EPIBT15_HM_DECAY.
  schedulers:  DEFAULT, GREEDY, MULTI_GREEDY
               (MULTI_GREEDY: расширение GREEDY с очередью до queue_depth задач
               на робота — lookahead для лучшего выбора head'а. Параметры
               уезжают через LORR_MULTI_GREEDY_QUEUE_DEPTH (default 2) и
               LORR_MULTI_GREEDY_SOURCE_WEIGHT (default 2). См.
               solution/src/scheduler/greedy/multi_task_greedy_scheduler.cpp.)
  guidances:   DISABLE, ENABLE
  executors:   DEFAULT, ROLLING, CHAIN_PUSH, SMART
  micro-planners: DISABLE, ENABLE
               (LORR_MICRO_PLANNER — per-tick жадный 1-step переплан в
               Executor::next_command, перезаписывает staged_actions per-tick.
               Combined-трек only; ENABLE требует --combined-mode для
               --disableStagedActionValidation. См. todo.md §8.5.).

Источники сценариев (минимум один обязателен, можно комбинировать):
  --scenarios NAME [NAME ...]         — имена из SCENARIOS
  --scenario-group GROUP [GROUP ...]  — пресеты: all, high-load, random-team, simple-team, test-system
  --input PATH                        — свой JSON (scenario="custom" в CSV)

По умолчанию ``logs/`` очищается перед прогоном (``--keep-logs`` чтобы оставить).
Папка ``results/`` также очищается перед каждым прогоном, чтобы CSV от
предыдущих (с другой матрицей/сценариями) не мешались со свежими.
Пишет CSV в ``--csv`` (default ``results/benchmark_results.csv``) — один файл
со всеми строками, плюс по одному CSV на сценарий (``results/<scenario>.csv``),
чтобы удобно было смотреть внутрь одного сценария.
Логи ячеек — ``logs/run_<tag>.log``, результаты симуляции — ``logs/out_<tag>.json``.
Каждая симуляция запускается с ``OMP_NUM_THREADS=1`` и т.п., чтобы параллельные
ячейки не оверсабскрайбили CPU.

Примеры:
  # одна ячейка:
  python3 scripts/benchmark.py \
      --scenarios random-1 --planners EPIBT --schedulers GREEDY --guidances DISABLE

  # все планировщики против DEFAULT/DISABLE на одном сценарии:
  python3 scripts/benchmark.py \
      --scenarios city \
      --planners DEFAULT PIBT CAUSAL_PIBT PIBT_TF EPIBT EPIBT_LNS EPIBT2 EPIBT2_LNS EPIBT5 \
      --schedulers DEFAULT --guidances DISABLE

  # пресет-группа + два guidance:
  python3 scripts/benchmark.py \
      --scenario-group high-load --planners EPIBT2 EPIBT2_LNS \
      --schedulers DEFAULT --guidances DISABLE ENABLE --steps 2000 --parallel 2

  # свип по глубине EPIBT — без пересборки, депт уезжает через env:
  python3 scripts/benchmark.py \
      --scenarios random-500 \
      --planners EPIBT(2) EPIBT(3) EPIBT(4) EPIBT(5) \
      --schedulers GREEDY --guidances DISABLE

  # сравнение micro-planner off/on (combined-трек) — executor каждый тик
  # перезаписывает staged_actions; требует --combined-mode для отключения
  # validate_staged_actions_prefix:
  python3 scripts/benchmark.py \
      --scenarios random-500 warehouse-fulfill \
      --planners "EPIBT(3)" \
      --schedulers GREEDY --guidances DISABLE \
      --micro-planners DISABLE ENABLE \
      --combined-mode

  # запуск задач из тест-системы LORR26 (см. solution/readme/test_system.md):
  # каждая задача поднимает свой -s (sim_ticks), -t (planCommTimeLimit) и
  # agentCounter (action cost) из TEST_SYSTEM_PARAMS — флаг --steps
  # игнорируется. Имена сценариев совпадают с теми, что сообщает eval-сервер.
  python3 scripts/benchmark.py \
      --scenarios maze-A maze-B iron \
      --planners EPIBT --schedulers GREEDY --guidances DISABLE

  # вся тест-система разом (11 задач):
  python3 scripts/benchmark.py \
      --scenario-group test-system \
      --planners EPIBT --schedulers GREEDY --guidances DISABLE
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import threading
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

# analyze_run — planner-agnostic motion-quality метрики, см. scripts/analyze_run.py.
sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    from analyze_run import analyze_run as _analyze_run  # type: ignore
    from analyze_run import write_traffic_heatmap_pngs as _write_traffic_heatmap_pngs  # type: ignore
    from analyze_run import load_map as _load_map  # type: ignore
except ImportError:
    _analyze_run = None
    _write_traffic_heatmap_pngs = None
    _load_map = None


# Палитра percentile-based heatmap-PNG (та же, что analyze_run.write_traffic_heatmap_pngs):
#   ≤P5 green → P5-20 yellow → P20-50 orange → P50-80 red → P80-100 purple, walls чёрные.
_HM_PNG_COLORS = ["#2ca02c", "#ffd700", "#ff7f0e", "#d62728", "#9467bd"]
_HM_PNG_LABELS = ["≤P5", "P5–P20", "P20–P50", "P50–P80", "P80–P100"]
_HM_PNG_PERCENTILES = (5, 20, 50, 80)


def render_heatmap_pngs_from_field(hm_field: dict, base_path: Path, cell_px: int = 6) -> dict:
    """Рендерит PNG-хитмапы напрямую из out.json["heatmap"] — поля, которое
    пишет C++ (src/heatmap.cpp, хук в driver.cpp). НЕ пересчитывает траектории
    в python: grids уже посчитаны в C++.

    hm_field — dict с ключами {rows, cols, names:[...], walls, visit, wait,
    forward, rotate}, где каждый grid — rows×cols список списков int.
    Пишет ``base_path-<name>.png`` для каждого name из names.
    Палитра/легенда идентичны analyze_run.write_traffic_heatmap_pngs.
    Возвращает dict[name -> bool] (успех записи каждого PNG)."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.colors import BoundaryNorm, ListedColormap
        import numpy as np
    except ImportError as ex:
        sys.stderr.write(f"matplotlib/numpy required for PNG heatmaps: {ex}\n")
        return {}

    if not isinstance(hm_field, dict):
        return {}
    rows = int(hm_field.get("rows", 0) or 0)
    cols = int(hm_field.get("cols", 0) or 0)
    if rows <= 0 or cols <= 0:
        return {}
    names = hm_field.get("names") or ["visit", "wait", "forward", "rotate"]
    walls_raw = hm_field.get("walls")
    if isinstance(walls_raw, list) and walls_raw:
        walls_np = np.array(walls_raw, dtype=float) > 0  # True = wall
    else:
        walls_np = np.zeros((rows, cols), dtype=bool)

    def _boundaries(arr_pos):
        a = np.asarray([v for v in arr_pos.ravel() if v > 0], dtype=float)
        if a.size == 0:
            return [float(i) for i in range(len(_HM_PNG_PERCENTILES) + 2)]
        lo, hi = 0.0, float(a.max())
        bs = [float(np.percentile(a, p)) for p in _HM_PNG_PERCENTILES]
        pts = [lo] + bs + [hi]
        eps = max(hi * 1e-9, 1e-9)
        for i in range(1, len(pts)):
            if pts[i] <= pts[i - 1]:
                pts[i] = pts[i - 1] + eps
        return pts

    cmap = ListedColormap(_HM_PNG_COLORS)
    cmap.set_bad(color="black")
    base_path.parent.mkdir(parents=True, exist_ok=True)

    result: dict = {}
    for name in names:
        grid = hm_field.get(name)
        if not isinstance(grid, list) or not grid:
            result[name] = False
            continue
        arr = np.array(grid, dtype=float)
        if arr.shape != (rows, cols):
            result[name] = False
            continue
        arr_masked = np.where(walls_np, np.nan, arr)
        boundaries = _boundaries(arr[~walls_np])
        norm = BoundaryNorm(boundaries, ncolors=len(_HM_PNG_COLORS), clip=True)

        fig_w = max(4.0, cols * cell_px / 100.0)
        fig_h = max(3.0, rows * cell_px / 100.0)
        fig, ax = plt.subplots(figsize=(fig_w, fig_h), dpi=100)
        im = ax.imshow(arr_masked, cmap=cmap, norm=norm,
                       interpolation="nearest", aspect="equal")
        ax.set_title(f"{name}-heatmap: {base_path.name}", fontsize=10)
        ax.set_xticks([])
        ax.set_yticks([])
        cbar = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
        bin_centers = [
            (boundaries[i] + boundaries[i + 1]) / 2.0
            for i in range(len(_HM_PNG_COLORS))
        ]
        cbar.set_ticks(bin_centers)
        cbar.set_ticklabels([
            f"{lbl}\n[{int(round(boundaries[i]))}–{int(round(boundaries[i + 1]))}]"
            for i, lbl in enumerate(_HM_PNG_LABELS)
        ])
        cbar.ax.tick_params(labelsize=7)
        cbar.set_label(f"{name} count (percentile bins)")

        out_path = base_path.parent / f"{base_path.name}-{name}.png"
        fig.tight_layout()
        fig.savefig(out_path, bbox_inches="tight")
        plt.close(fig)
        result[name] = True
    return result


ACTION_PAIR_RE = re.compile(r"([FRCWT])\s+(\d+)")

# Метрики из C++ metrics.* (out.json) → колонки CSV. Имя = dot-путь:
# motion.* / planner.* / planner.epibtx.* / scheduler.* / executor.*.
#
# Дорогие path-метрики (tst*, path_subopt, detour, hotspot, thr_* throughput-
# dynamics, zero_task — дублирует scheduler.zero_task_pct) УБРАНЫ: их считал
# только python-analyze (минуты-часы на fulfill/iron), C++ их не считает → были
# всегда пустыми. Нужны снова — верни python-analyze (LORR_BENCH_NO_ANALYZE
# unset + убрать C++-metrics) или портируй в motion_metrics.cpp.
MOTION_METRIC_FIELDS = [
    # motion — как реально ходят агенты (C++ metrics.motion, всегда заполнены).
    "motion.dead_tick_fraction",        # доля тиков, где ни один агент не делает F (система встала)
    "motion.stuck_agent_pct_500t",      # % агентов в soft-deadlock (≥ T/4 без смены клетки)
    "motion.congestion_share_of_wait",  # доля W из-за алгоритма (не симулятор-delay) = пробки/паровозики
    "motion.motion_ratio",              # доля F / (F+R+C+W+T)
    "motion.rotation_overhead",         # (R+C)/F — крутится ли агент больше, чем едет
    "motion.util_avg",                  # средняя загрузка агента (доля активных тиков)
    "motion.util_std",                  # разброс загрузки между агентами
    "motion.first_dead_tick",           # первый тик, где НИ ОДИН агент не сделал F (система замерла; пусто = не замирала)
    "motion.max_dead_run",              # самая длинная непрерывная серия таких «мёртвых» тиков

    # Имена колонок = dot-путь в out.json["metrics"] (planner.epibtx.* и т.д. —
    # сразу видно происхождение). motion.* оставлены без префикса (легаси-колонки).
    # Tier P — planner-side (что солвер РЕШИЛ, из C++ metrics.planner vs plannerPaths).
    "planner.motion_ratio",       # доля F в ЗАПЛАНИРОВАННОМ горизонте (vs actual motion_ratio)
    "planner.wait_share",         # доля W/T, которые планер сам поставил (планер не нашёл путь / паровозик)
    "planner.rotate_share",       # доля R/C в запланированном горизонте (кручение вместо езды)
    "planner.f_reject_rate",      # доля запланированных F, ставших не-F на исполнении (collision/executor gap)
    # Внутренности АКТИВНОГО солвера (под -DLORR_STATS; benchmark.py собирает с ним по
    # умолчанию, submission/--no-stats — без). В out.json пишутся под ТОЧНЫМ типом
    # планера: metrics.planner.<тип> (epibtx_lns / epibt / pibt / causal_pibt / msepibtx /
    # epibtx_tick / pepibtx_lns2 / tfog_* / …). Колонки CSV берутся из стабильного
    # mirror metrics.planner.active (= данные активного планера, имя не зависит от типа).
    # Поле заполнено, только если данный солвер его отслеживает (иначе пусто).
    "planner.active.calls",            # число вызовов солвера (boundary'ев)
    "planner.active.backend_build_time_ms", # ОДНОРАЗОВЫЙ build backend (HM+graph+ops ДО первого solve), мс
    "planner.active.preprocess_time_ms_avg", # PER-SOLVE preprocess (clear: чистка+построение ДО solve-цикла), мс
    "planner.active.solve_time_ms_avg",  # средн. время solve-фазы, мс (у всех)
    "planner.active.solve_time_ms_max",  # макс. время solve-фазы, мс
    "planner.active.solve_time_ms_p50",  # медиана времени solve по boundary'ям
    "planner.active.solve_time_ms_p95",  # p95 (avg прячет редкие дорогие solve)
    "planner.active.planned_wait_share", # доля агентов с W первым действием (у всех; из horizon)
    # Перебор операций (EPIBT / EPIBTX / MSEPIBTX-семейство):
    "planner.active.op_considered_avg",      # средн. операций рассмотрено за boundary
    "planner.active.op_accepted_avg",        # средн. операций принято за boundary
    "planner.active.op_accept_rate",         # accepted/considered (эффективность перебора)
    # EPIBTX-цепочка (recursion / LNS / build-исходы / push-chain / фазовые тайминги):
    "planner.active.recursion_avg",    # средн. рекурсивных push'ей в build() за вызов
    "planner.active.recursion_max",    # макс. рекурсивных push'ей за вызов
    "planner.active.chain_depth_max",  # макс. глубина push-chain рекурсии за прогон
    "planner.active.lns.sweeps_avg",   # средн. LNS-свипов за вызов (нет у не-LNS)
    "planner.active.lns.sweeps_max",   # макс. LNS-свипов за вызов
    "planner.active.lns.sweeps_accepted_avg", # средн. свипов, принявших улучшение
    "planner.active.lns.accept_rate",  # accepted/sweeps — «пустые» ли свипы
    "planner.active.lns.recursion_avg",# средн. рекурсии внутри LNS-фазы за вызов
    "planner.active.lns.solve_time_ms_avg", # средн. время LNS-фазы, мс (сколько LNS реально получил)
    "planner.active.build_total_avg",        # средн. вызовов build() за boundary
    "planner.active.build_reject_share",     # доля build, вернувших REJECTED
    "planner.active.build_timeout_share",    # доля build, прерванных deadline
    "planner.active.accept_first_try_share", # доля accept без push-chain
    "planner.active.accept_via_chain_share", # доля accept через push-chain
    "planner.active.push_chain_depth_avg",   # средн. глубина push-chain
    "planner.active.agents_wait_final_share",# доля агентов с W первым действием (флот встаёт)
    "planner.active.agents_skipped_init_avg",# средн. агентов, брошенных на init за boundary (всплеск = gridlock)
    "planner.active.cleanup_time_ms_avg",         # средн. время фазы cleanup, мс
    "planner.active.init_smart_dist_time_ms_avg", # средн. время фазы init smart_dist, мс
    # MT-планеры PEPIBTX / PEPIBTX_LNS — постройка раундами + (опц.) LNS воркерами.
    # Потери параллелизма видны по fail/busy/overflow (отброшенный chain = выброшенная работа).
    "planner.active.mt.workers",             # число воркеров (0/пусто = MT не гонялся)
    "planner.active.mt.rounds_avg",          # средн. раундов construction-фазы за boundary
    "planner.active.mt.rounds_max",          # макс. раундов (упор в cap=4?)
    "planner.active.mt.iterations_avg",      # средн. итераций воркеров за boundary
    "planner.active.mt.chains_accepted_avg", # средн. chain'ов, дошедших до commit
    "planner.active.mt.chain_accept_rate",   # accepted/iterations — доля полезных попыток
    "planner.active.mt.commits_ok_avg",      # средн. успешных commit'ов
    "planner.active.mt.commits_failed_avg",  # средн. commit'ов, отклонённых validation'ом
    "planner.active.mt.commit_fail_share",   # failed/(ok+failed) — конкуренция за слоты
    "planner.active.mt.commit_noop_share",   # доля пустых commit'ов (re-place в тот же op) — полезность LNS-итераций
    "planner.active.mt.construct_time_ms_avg", # средн. время construction-фазы, мс
    "planner.active.mt.lns_time_ms_avg",     # средн. время MT-LNS-фазы, мс
    "planner.active.mt.lns_time_share",      # lns/(construct+lns) — сколько бюджета реально достаётся LNS
    "planner.active.mt.claim_busy_avg",      # средн. отказов CAS-claim (конкуренция за агентов)
    "planner.active.mt.overlay_overflows_avg", # средн. chain'ов, отброшенных переполнением overlay
    "planner.active.mt.stale_aborts_avg",    # средн. chain'ов, отброшенных stale-base
    "planner.active.mt.cluster_attempts_avg",# средн. попыток MT-cluster-destroy за boundary
    "planner.active.mt.cluster_commit_rate", # доля кластерных попыток, изменивших состояние
    "planner.active.mt.committed_delta_avg", # средн. закоммиченного прироста score
    # ALNS-операторы MT-LNS-фазы (LORR_PEPIBTX_ALNS; пусто при off). На оператор:
    # attempts_avg (куда ушли попытки), wrote_rate (доля реально изменивших
    # состояние), delta_avg (вклад в score), time_ms_avg (wall-стоимость).
    "planner.active.mt.alns.replace.attempts_avg",
    "planner.active.mt.alns.replace.wrote_rate",
    "planner.active.mt.alns.replace.delta_avg",
    "planner.active.mt.alns.replace.time_ms_avg",
    "planner.active.mt.alns.gap.attempts_avg",
    "planner.active.mt.alns.gap.wrote_rate",
    "planner.active.mt.alns.gap.delta_avg",
    "planner.active.mt.alns.gap.time_ms_avg",
    "planner.active.mt.alns.stuck.attempts_avg",
    "planner.active.mt.alns.stuck.wrote_rate",
    "planner.active.mt.alns.stuck.delta_avg",
    "planner.active.mt.alns.stuck.time_ms_avg",
    "planner.active.mt.alns.hot.attempts_avg",
    "planner.active.mt.alns.hot.wrote_rate",
    "planner.active.mt.alns.hot.delta_avg",
    "planner.active.mt.alns.hot.time_ms_avg",
    "planner.active.mt.alns.cluster.attempts_avg",
    "planner.active.mt.alns.cluster.wrote_rate",
    "planner.active.mt.alns.cluster.delta_avg",
    "planner.active.mt.alns.cluster.time_ms_avg",
    # Planner dispatch (метрики, собираемые ВНУТРИ straple Planner-иерархии, из
    # metrics.planner.dispatch). Наполняются только в PlannerMode::DEFAULT (bridge-driven);
    # в STEP/TICK (flagship) planner вызывается из executor → эти колонки пустые.
    "planner.dispatch.calls",          # число вызовов Planner::run()
    "planner.dispatch.solve_ms_avg",   # средн. время solve, мс
    "planner.dispatch.solve_ms_max",   # макс. время solve, мс
    "planner.dispatch.horizon_cells_avg", # средн. длина horizon (Σ агенты×глубина)
    "planner.dispatch.empty_share",    # доля вызовов с пустым планом
    # Scheduler dispatch (метрики, собираемые ВНУТРИ straple Scheduler-иерархии, из
    # metrics.scheduler.dispatch). В отличие от planner.dispatch.* наполняются и на
    # флагмане: scheduler гоняется на S-треке каждый scheduler-tick.
    "scheduler.dispatch.calls",            # число вызовов Scheduler::get()
    "scheduler.dispatch.solve_ms_avg",     # средн. время get() wrapper'а, мс
    "scheduler.dispatch.solve_ms_max",     # макс. время get() wrapper'а, мс
    "scheduler.dispatch.update_ms_avg",     # средн. время фазы update, мс
    "scheduler.dispatch.rebuild_dp_time_ms_avg", # средн. время фазы rebuild_dp, мс
    "scheduler.dispatch.solve_phase_ms_avg",# средн. время фазы solve, мс
    # Reassign-thrash диагностика (задача 47, metrics.scheduler.reassign — метрика работы
    # шедулера). Main-thread счётчик смен committed-задачи: switch_before_open = агенту
    # сменили НЕначатую цель до того, как он к ней доехал (истинный thrash), per_tick —
    # нормировка по картам. Series (кривые scheduler.reassign.series) в CSV не идут.
    "scheduler.reassign.observed_ticks",
    "scheduler.reassign.committed_switch_total",
    "scheduler.reassign.switch_before_open_total",
    "scheduler.reassign.switch_after_gone_total",
    "scheduler.reassign.agents_ever_thrashed",
    "scheduler.reassign.max_switches_before_open",
    "scheduler.reassign.switch_before_open_per_tick",
    # Scheduler-агрегат активного шедулера (под -DLORR_STATS). В out.json пишется под
    # ТОЧНЫМ типом: metrics.scheduler.<тип> (topk_hungarian_greedy / greedy / lns / lns2 /
    # ssp_greedy / hungarian_greedy / multi_greedy / default). Колонки CSV — из стабильного
    # mirror metrics.scheduler.active. Поле заполнено, только если шедулер его отслеживает.
    "scheduler.active.calls",               # число scheduler-run'ов
    "scheduler.active.solve_time_ms_avg",   # средн. solve, мс (у всех)
    "scheduler.active.solve_time_ms_max",   # макс. solve, мс
    "scheduler.active.solve_time_ms_p50",   # медиана solve по run'ам
    "scheduler.active.solve_time_ms_p95",   # p95 solve (хвост, который бьёт по бюджету)
    "scheduler.active.agents_without_task_avg", # средн. агентов без задачи за run
    "scheduler.active.agents_without_task_max", # макс. агентов без задачи за run
    # dp-common (DpScheduler-семейство: greedy/topk/hungarian/ssp/lns/lns2):
    "scheduler.active.free_tasks_avg",      # средн. свободных задач (растёт = затор очереди)
    "scheduler.active.free_tasks_max",      # макс. свободных задач
    "scheduler.active.free_agents_avg",     # средн. свободных роботов
    "scheduler.active.free_agents_max",     # макс. свободных роботов
    "scheduler.active.fixed_taken_avg",     # средн. уже занятых задач
    "scheduler.active.budget_remaining_time_ms_avg", # средн. запас бюджета solve, мс
    "scheduler.active.budget_remaining_time_ms_min", # худший запас (<0 = таймаут шедулера)
    # TOPK_HUNGARIAN_GREEDY-специфика:
    "scheduler.active.hungarian_share",     # доля run'ов в режиме Hungarian (<1 = сполз в greedy)
    "scheduler.active.refine_churn_avg",    # средн. реассайнов/steal за run (thrash; гейт sum>0)
    "scheduler.active.topk_unique_tasks_avg", # средн. рассмотренных кандидат-задач
    "scheduler.active.hungarian_assigned_real_avg",  # средн. реальных Hungarian-назначений за run
    "scheduler.active.hungarian_assigned_dummy_avg", # средн. dummy-назначений за run
    "scheduler.active.hungarian_dummy_share", # доля Hungarian-назначений на dummy (рост = тихий сполз в greedy при mode=1)
    "scheduler.active.hungarian_solve_time_ms_avg", # средн. время JV-решателя Hungarian, мс
    "scheduler.active.topk_build_time_ms_avg",      # средн. время построения top-K cost-матрицы, мс
    # dp-common rebuild_dp starvation (все DpScheduler; гейт по rdp_robots_processed):
    "scheduler.active.rdp_exit_deadline_sum",  # Σ rebuild_dp-выходов по deadline (>0 = dp[r] stale → назначения на устаревших дистанциях)
    "scheduler.active.rdp_robots_processed_avg", # средн. пересобранных dp[r] за run (denominator для coverage)
    # LNS/LNS2-специфика:
    "scheduler.active.lns_iters_avg",       # средн. LNS-итераций за run
    "scheduler.active.lns_accepted_avg",    # средн. принятых LNS-ходов за run
    # Tier S — scheduler-side (как назначались задачи, из C++ metrics.scheduler).
    "scheduler.idle_agent_share",     # доля agent-тиков без задачи (-1): scheduler не загружает флот
    "scheduler.assignments_per_agent",# среднее число назначений реальных задач на агента
    "scheduler.reassignment_rate",    # доля real→real переназначений без простоя (churn/разворот, бич warehouse)
    "scheduler.zero_task_pct",        # % агентов, не завершивших ни одной задачи (starvation)
    "scheduler.tasks_per_agent_avg",  # среднее завершённых задач на агента
    "scheduler.tasks_per_agent_std",  # разброс завершённых задач (неравномерность загрузки)
    "scheduler.tasks_per_agent_max",  # максимум завершённых задач одним агентом
    "scheduler.avg_service_ticks",    # среднее время reveal→завершение задачи (медленный поток)
    "scheduler.service_ticks_p50",    # медиана времени жизни задачи (среднее прячет правый хвост)
    "scheduler.service_ticks_p90",    # 90-й перцентиль времени жизни задачи
    "scheduler.service_ticks_p99",    # 99-й перцентиль (голодающие задачи: p99≫p50 = единицы висят вечно)
    "scheduler.unfinished_task_pct",  # % раскрытых задач, не завершённых к концу (backlog/затор)
    # Tier E — executor-side (время выполнения, из C++ metrics.executor / executorTimes).
    "executor.avg_ms",                # среднее время executor->next_command на тик (мс)
    "executor.max_ms",                # максимальное время executor на тик (мс)
    "executor.p50_ms",                # медиана времени executor на тик
    "executor.p95_ms",                # p95 времени executor на тик
    # Executor-агрегат активного executor'а (под -DLORR_STATS). В out.json пишется под
    # ТОЧНЫМ типом: metrics.executor.<тип> (priority_tpg / rolling / chain_push / smart /
    # default). Колонки CSV — из стабильного mirror metrics.executor.active. Диагностика
    # считается на уровне диспатча next_command (поведение флота, не политики).
    "executor.active.calls",                 # число тиков в серии (вызовов next_command)
    "executor.active.agents_go_avg",         # средн. агентов с командой GO на тик
    "executor.active.agents_go_max",         # макс. агентов с командой GO на тик
    "executor.active.agents_stop_avg",       # средн. агентов с командой STOP/WAIT на тик
    "executor.active.agents_stop_max",       # макс. агентов с командой STOP/WAIT на тик
    # Давление/застой по тикам:
    "executor.active.headguard_rewrites_avg",# средн. GO→STOP, перебитых head-conflict guard'ом на тик
    "executor.active.headguard_rewrites_max",# макс. перебитых guard'ом на тик (пик head-conflict давления)
    "executor.active.agents_in_delay_avg",   # средн. агентов в симуляторном delay на тик
    "executor.active.agents_in_delay_max",   # макс. агентов в delay (delay-шторм)
    "executor.active.agents_stuck_avg",      # средн. застрявших агентов (soft-deadlock) на тик
    "executor.active.agents_stuck_max",      # макс. застрявших (пик затора)
    # Tier ENV — environment-side (физическое состояние карты по тикам, под
    # -DLORR_STATS, из metrics.environment.*): снимок env->system_states, не
    # executor-команды (per-tick массивы — только в json).
    "environment.calls",                  # число тиков в серии (снимков окружения)
    "environment.agents_moving_avg",      # средн. агентов в движении (FW/CR/CCR) на тик
    "environment.agents_moving_max",      # макс. агентов в движении на тик
    "environment.agents_waiting_avg",     # средн. агентов без движения (W/NA) на тик
    "environment.agents_waiting_max",     # макс. агентов без движения на тик
    # Tier T — throughput (сколько задач закрыто + динамика, из C++ metrics.throughput).
    "throughput.finished",            # всего завершено задач (= numTaskFinished)
    "throughput.q4_q1_ratio",         # завершено в посл. четверти / первой: <1 замедлились (застряли), >1 разогнались (пусто на коротких прогонах: q1≈0 warm-up)
    "throughput.ramp_up_ticks",       # тик выхода на режим (первое окно с темпом ≥50% пика)
    # Tier L — loiter (агенты, залипшие в маленькой области надолго; из C++ metrics.loiter).
    "loiter.agent_ticks_frac",        # доля agent-тиков в loiter-эпизодах (прокси congestion)
    "loiter.episodes",                # число loiter-эпизодов (>= min_episode подряд confined)
    "loiter.midtask_episodes",        # из них с активной задачей (патология, не парковка)
    "loiter.max_episode_ticks",       # самый длинный эпизод (тики)
    "loiter.worst_agent",             # агент с наибольшим суммарным loiter-временем
    "loiter.worst_agent_ticks",       # его суммарные loiter-тики
    # Tier B — bee/oscillation (агент ДВИЖЕТСЯ впустую, туда-сюда; analyze_run.metrics_bee).
    # Ортогонально loiter (тот ловит стояние/confined). См. epibtx/bee_fulfillc_research.md.
    "bee.agent_ticks_frac",           # доля ВСЕХ agent-тиков в пчелиных окнах (headline)
    "bee.of_moving_frac",             # доля ДВИЖУЩИХСЯ окон, оказавшихся холостыми (не разбавлено стоянием)
    "bee.mean_progress_eff",          # средний net_disp/moves движущихся окон (1=прямо к цели, ↓=блуждание)
    "bee.episodes",                   # число пчелиных эпизодов
    "bee.max_episode_ticks",          # самый длинный эпизод кружения
    "bee.worst_agent",                # агент с наибольшим суммарным bee-временем
    "bee.worst_agent_ticks",          # его суммарные bee-тики
]


# Plan stats (ps_*) — статистика солвера из plan_stats.{hpp,cpp}, заполняется
# ТОЛЬКО семейством MSEPIBTX (sidecar out.json.plan_stats.json). На текущем
# флагмане EPIBTX они всегда пустые → УБРАНЫ из CSV (2026-06), чтобы не плодить
# пустые колонки. EPIBTX-эквивалент — колонки `planner_epibtx_*` (из C++
# metrics.planner.epibtx, всегда заполнены). Если бенчишь MSEPIBTX и нужны ps_*
# в таблице — верни список ниже (данные по-прежнему в sidecar-JSON).
PLAN_STATS_FIELDS: list[str] = []


MATRIX_CSV_FIELDNAMES = [
    "task type",
    "scenario",
    "map type",
    "test id",
    "scheduler type",
    "planner type",
    "graph guidance type",
    "executor",
    "micro planner",
    "agents num",
    "steps num",
    "action cost",
    "plan budget (ms)",
    "finished tasks",
    "throughput",
    "F",
    "R",
    "C",
    "w",
    "T",
    "total actions",
    "F dur",
    "R dur",
    "C dur",
    "w dur",
    "T dur",
    "total dur",
    "avg step time (ms)",
    "avg scheduler time (ms)",
    "avg planner time (ms)",
    "avg executor time (ms)",
    "schedule errors",
    "planner errors",
    # Executor predict-quality (см. solution/src/executor/executor_dispatch.cpp).
    # Механика метрики: «что планер получил на вход» vs «что реально на момент,
    # когда его план начинает исполняться». Источник зависит от planner mode:
    #   DEFAULT   — log_predict_mismatch в DEFAULT-ветке process_new_plan
    #     (curr_states = предикт прошлого round'а vs system_states сейчас);
    #   STEP      — на step boundary: launch-предикт vs actual на consume;
    #   SYNC_STEP — нулевые round'ы (солвер видит фактическое состояние);
    #   TICK      — per-tick resolve от фактического состояния: round'ов нет,
    #     ячейки пустые.
    # Среднее за прогон, по round'ам с cmp>0 (microavg):
    #   pos miss %      — % агентов где predicted.location != actual.location
    #   node miss %     — % агентов где (loc, ori) != (actual_loc, actual_ori)
    #   predict mh avg  — средний manhattan predicted→actual на сравненного агента
    # Высокое значение => planner работал от устаревшей картины состояния.
    "pos miss %",
    "node miss %",
    "predict mh avg",
    "exit code",
    "wall time (s)",
    "note",
] + MOTION_METRIC_FIELDS + PLAN_STATS_FIELDS


def _fmt_metric(v) -> str:
    """Форматирование метрик для CSV: целые без дробной части (38, не 38.0000),
    дробные без хвостовых нулей (0.114607, 0 вместо 0.000000), 'nan' для NaN."""
    try:
        x = float(v)
    except (TypeError, ValueError):
        return ""
    if x != x:  # NaN
        return "nan"
    if x == int(x) and abs(x) < 1e15:
        return str(int(x))
    s = f"{x:.6f}".rstrip("0").rstrip(".")
    return s if s else "0"


def repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


_HEARTBEAT_LOCK = threading.Lock()
_HEARTBEAT_STATE = {
    "phase": "init",
    "message": "",
    "start_t": time.perf_counter(),
}


def heartbeat_set(phase: str | None = None, message: str | None = None) -> None:
    """Обновляет фазу/сообщение heartbeat'а. Безопасно из любого треда."""
    with _HEARTBEAT_LOCK:
        if phase is not None:
            _HEARTBEAT_STATE["phase"] = phase
        if message is not None:
            _HEARTBEAT_STATE["message"] = message


def _heartbeat_emit() -> None:
    with _HEARTBEAT_LOCK:
        phase = _HEARTBEAT_STATE["phase"]
        message = _HEARTBEAT_STATE["message"]
        elapsed = time.perf_counter() - _HEARTBEAT_STATE["start_t"]
    suffix = f" {message}" if message else ""
    print(
        f"[hb] phase={phase} elapsed={elapsed:.1f}s{suffix}",
        file=sys.stderr,
        flush=True,
    )


def _heartbeat_loop(interval: float, stop_event: threading.Event) -> None:
    # Первая строка — сразу, чтобы наблюдатель снаружи (например, polling
    # из run_remote.sh) видел signal of life в первые секунды, а не ждал
    # interval после старта процесса.
    _heartbeat_emit()
    while not stop_event.wait(interval):
        _heartbeat_emit()


def start_heartbeat(interval: float) -> threading.Event | None:
    """Запускает фоновой поток-heartbeat. Возвращает stop_event или None.

    interval <= 0 отключает heartbeat. Поток — daemon, поэтому процесс
    не подвисает при неожиданном выходе main(); явный stop_event.set()
    в finally — для чистой остановки.
    """
    if interval <= 0:
        return None
    with _HEARTBEAT_LOCK:
        _HEARTBEAT_STATE["start_t"] = time.perf_counter()
    stop_event = threading.Event()
    thread = threading.Thread(
        target=_heartbeat_loop,
        args=(interval, stop_event),
        daemon=True,
        name="benchmark-heartbeat",
    )
    thread.start()
    return stop_event


# Preset name -> (path relative to repo root, map type label for CSV).
# random32.domain — карта 32×32 с готовыми пресетами команд;
# random64.domain — 64×64 (400/500 агентов для разной плотности).
_RANDOM64_1 = "example_problems/random64.domain/random-example_1.json"
_RANDOM64_100 = "example_problems/random64.domain/random-example_100.json"
_RANDOM64_200 = "example_problems/random64.domain/random-example_200.json"
_RANDOM64_300 = "example_problems/random64.domain/random-example_300.json"
_RANDOM64_400 = "example_problems/random64.domain/random-example_400.json"
_RANDOM64_500 = "example_problems/random64.domain/random-example_500.json"
_RANDOM64_600 = "example_problems/random64.domain/random-example_600.json"
_RANDOM64_700 = "example_problems/random64.domain/random-example_700.json"
_RANDOM64_800 = "example_problems/random64.domain/random-example_800.json"
_RANDOM64_1000 = "example_problems/random64.domain/random-example_1000.json"
_RANDOM64_1500 = "example_problems/random64.domain/random-example_1500.json"
_RANDOM64_2000 = "example_problems/random64.domain/random-example_2000.json"
_RANDOM64_2500 = "example_problems/random64.domain/random-example_2500.json"
_RANDOM64_3000 = "example_problems/random64.domain/random-example_3000.json"
_RANDOM64_3500 = "example_problems/random64.domain/random-example_3500.json"
_ROOM_1 = "example_problems/room.domain/room-example_1.json"
_ROOM_100 = "example_problems/room.domain/room-example_100.json"
_ROOM_150 = "example_problems/room.domain/room-example_150.json"
_ROOM_250 = "example_problems/room.domain/room-example_250.json"
_ROOM_300 = "example_problems/room.domain/room-example_300.json"
_ROOM_400 = "example_problems/room.domain/room-example_400.json"
_ROOM_500 = "example_problems/room.domain/room-example_500.json"
_ROOM_600 = "example_problems/room.domain/room-example_600.json"
_ROOM_700 = "example_problems/room.domain/room-example_700.json"
_ROOM_800 = "example_problems/room.domain/room-example_800.json"
_MAZE_1 = "example_problems/maze.domain/maze-example_1.json"
_MAZE_40 = "example_problems/maze.domain/maze-example_40.json"
_MAZE_50 = "example_problems/maze.domain/maze-example_50.json"
_MAZE_80 = "example_problems/maze.domain/maze-example_80.json"
_MAZE_120 = "example_problems/maze.domain/maze-example_120.json"
_MAZE_160 = "example_problems/maze.domain/maze-example_160.json"
_MAZE_200 = "example_problems/maze.domain/maze-example_200.json"
_MAZE_300 = "example_problems/maze.domain/maze-example_300.json"
_MAZE_400 = "example_problems/maze.domain/maze-example_400.json"
_MAZE_500 = "example_problems/maze.domain/maze-example_500.json"
_MAZE_600 = "example_problems/maze.domain/maze-example_600.json"
_IRON_10K = "example_problems/iron_harvest.domain/iron-example_10000.json"

# Параметры тест-системы LORR26 (см. solution/readme/test_system.md).
# Каждой задаче из таблицы — отдельный JSON-конфиг с правильными
# `teamSize` и `agentCounter` (action cost). sim_ticks (-s) и plan_budget_ms
# (-t) — runtime-параметры lifelong, прокидываются через CLI; в JSON их нет.
#
# Имена сценариев совпадают с теми, что сообщает eval-сервер
# (`--scenarios maze-A maze-B iron` и т.п.). Недостающие .agents/.tasks
# под нужное число агентов сгенерированы scripts/generate_test_system_inputs.py
# (для fulfill-A/B/C, bos, orz). Для iron, room-A/B, rand-A, maze-A/B
# используются starter-kit-файлы — N совпадает.
#
# rand-B..rand-D — отладочные клоны eval-задач на random64.domain (та же
# карта random-64-64-10 и N=1500, что у rand-A, но (action_cost, plan_budget)
# из соответствующей eval-задачи). Лежат в этом словаре только ради дефолтных
# `sim_ticks` / `plan_budget_ms`, чтобы `--scenarios rand-B` работало без
# явных `--steps` / `--plan-budget-ms`. В группу `test-system` НЕ входят
# (на eval-сервере их нет, см. _TEST_SYSTEM_GROUP_KEYS ниже).
TEST_SYSTEM_PARAMS: dict[str, dict] = {
    "fulfill-C": {
        "input": "example_problems/warehouse.domain/fulfill-C.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    # fulfill-C-1 / fulfill-C-2 / fulfill-C-3 — delay-стресс клоны fulfill-C (та же
    # карта, те же старты агентов/поток задач, agentCounter=10). Отличается ТОЛЬКО
    # delayConfig: калиброванная ЛЕСТНИЦА интенсивности delay. Доля агентов в delay
    # ≈ pDelay × avg_duration (avg_dur=(min+max)/2 при gaussMeanRatio=0.5) —
    # эмпирически подтверждено (C: 0.003×5=1.5%→150/10000; старый C-1: 0.01×75=75%).
    # Уровни ПЕРЕСОБРАНЫ 2026-07-12 (прежние 50-100/100-200 обнуляли throughput —
    # 75-100% агентов заморожены, finished 657/0): C≈1.5% (0.003, 2-8),
    # C-1≈6% (0.005, 6-18), C-2≈18% (0.009, 10-30), C-3≈34% (0.013, 12-40). Цель —
    # найти уровень delay, где STEP-десинк расходится с SYNC_STEP (STEP слепо
    # доверяет горизонту весь ac=10 интервал). Гоняются на 10000 тиков (user-pref).
    # НЕ на eval-сервере (не в _TEST_SYSTEM_GROUP_KEYS).
    "fulfill-C-1": {
        "input": "example_problems/warehouse.domain/fulfill-C-1.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-2": {
        "input": "example_problems/warehouse.domain/fulfill-C-2.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-3": {
        "input": "example_problems/warehouse.domain/fulfill-C-3.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    # fulfill-C-4 / C-5 / C-6 — калибровочная лестница под EVAL fulfill-C (задача 51):
    # jestче C-3, magnitude const 12-40 (avg 26), крутим ТОЛЬКО pDelay. Доля
    # agents-in-delay ≈ pDelay×26: C-4≈42% (0.016), C-5≈55% (0.021), C-6≈65% (0.025).
    # sim_ticks=25000 (eval-режим). Цель — уровень delay, где EPIBTX(3) djl=6 @25k
    # даёт STEP≈9678 и SYNC_STEP≈11368 (eval-сигнатура #71/#72). НЕ на eval-сервере.
    "fulfill-C-4": {
        "input": "example_problems/warehouse.domain/fulfill-C-4.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-5": {
        "input": "example_problems/warehouse.domain/fulfill-C-5.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-6": {
        "input": "example_problems/warehouse.domain/fulfill-C-6.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    # fulfill-C-7..C-10 — 2x2 матрица РАСПРЕДЕЛЕНИЙ delay (eval-параметры "Delay event
    # distribution" Bernoulli/Poisson x "Delay duration distribution" Uniform/Gaussian)
    # при фикс. magnitude 6-18 и pDelay=0.033 (~40% agents-in-delay, где STEP≈9678).
    # Изолирует, даёт ли какое-то распределение знак-переворот SYNC>STEP (eval-сигнатура).
    #   C-7 poisson+gaussian | C-8 poisson+uniform | C-9 bernoulli+gaussian | C-10 bernoulli+uniform
    "fulfill-C-7": {
        "input": "example_problems/warehouse.domain/fulfill-C-7.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-8": {
        "input": "example_problems/warehouse.domain/fulfill-C-8.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-9": {
        "input": "example_problems/warehouse.domain/fulfill-C-9.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-10": {
        "input": "example_problems/warehouse.domain/fulfill-C-10.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    # fulfill-C-11..C-13 — гипотеза "КОРОТКИЙ+ЧАСТЫЙ delay": magnitude 1-3 (avg2, << action_cost
    # 10), лестница частоты pDelay 0.10/0.20/0.30 → ~20/40/60% agents-in-delay. Проверяем, даёт
    # ли короткий частый delay знак-переворот SYNC>STEP (mid-primitive рассинхрон каждый тик).
    "fulfill-C-11": {
        "input": "example_problems/warehouse.domain/fulfill-C-11.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-12": {
        "input": "example_problems/warehouse.domain/fulfill-C-12.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-13": {
        "input": "example_problems/warehouse.domain/fulfill-C-13.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    # fulfill-C-D1/D2 (+H) — DISTANCE-BASED клоны потока задач (гипотеза H-taskdist,
    # задача 51): errand-цепочки по бакет-механике официального генератора
    # (веса бакетов 1/2^i, равномерно внутри). D1 = 8 бакетов (сегмент ~93 BFS-клеток
    # vs 215 у random), D2 = 20 бакетов (сегмент ~37). Суффикс H = жёсткий delay как
    # C-7 (pDelay 0.033, mag 6-18, ~40% agents-in-delay); без H — base delay (~1.5%).
    # Цель — воспроизвести eval-сигнатуру SYNC>STEP через структуру задач.
    "fulfill-C-D1": {
        "input": "example_problems/warehouse.domain/fulfill-C-D1.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-D2": {
        "input": "example_problems/warehouse.domain/fulfill-C-D2.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-D1H": {
        "input": "example_problems/warehouse.domain/fulfill-C-D1H.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "fulfill-C-D2H": {
        "input": "example_problems/warehouse.domain/fulfill-C-D2H.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "fulfill-B": {
        "input": "example_problems/warehouse.domain/fulfill-B.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 20000,
        "plan_budget_ms": 900,
    },
    "fulfill-A": {
        "input": "example_problems/warehouse.domain/fulfill-A.json",
        "map_type": "WAREHOUSE",
        "sim_ticks": 30000,
        "plan_budget_ms": 5000,
    },
    "room-B": {
        "input": "example_problems/room.domain/room-B.json",
        "map_type": "ROOM",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "room-A": {
        "input": "example_problems/room.domain/room-A.json",
        "map_type": "ROOM",
        "sim_ticks": 3000,
        "plan_budget_ms": 600,
    },
    # room-A-*/room-B-* — variant датасет вокруг eval-задач room-A/room-B (та же
    # карта room-64-64-16, те же старты N=200, agentCounter, timing, delayConfig),
    # меняется ТОЛЬКО поток задач: -1/-2 uniform (разный seed), -3 short-haul,
    # -4 multi-stop 3..5 errand'ов. Тот же (map, N, action_cost) → наследуют
    # ROOM_A/ROOM_B per-test config. Генератор scripts/generate_ab_variants.py.
    # НЕ на eval-сервере (не в _TEST_SYSTEM_GROUP_KEYS) и НЕ в ROOM_MAP_SCENARIOS.
    "room-A-1": {"input": "example_problems/room.domain/room-A-1.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-A-2": {"input": "example_problems/room.domain/room-A-2.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-A-3": {"input": "example_problems/room.domain/room-A-3.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-A-4": {"input": "example_problems/room.domain/room-A-4.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-B-1": {"input": "example_problems/room.domain/room-B-1.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "room-B-2": {"input": "example_problems/room.domain/room-B-2.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "room-B-3": {"input": "example_problems/room.domain/room-B-3.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "room-B-4": {"input": "example_problems/room.domain/room-B-4.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    # room-ab-sys суита (scripts/generate_ab_variants.py --absys): «как тест-система»
    # вокруг room-A/B — db* = distance-based (бакет-механика официального генератора,
    # B=8), ag* = НОВЫЕ старты агентов + родной eval-match short-haul поток
    # (R150/R130), agdb = новые старты + distance-based. Наследуют timing эталонов.
    # Группа --scenarios room-ab-sys; в группу room НЕ входят (_AB_VARIANT_KEYS).
    "room-A-db1": {"input": "example_problems/room.domain/room-A-db1.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-A-db2": {"input": "example_problems/room.domain/room-A-db2.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-A-ag1": {"input": "example_problems/room.domain/room-A-ag1.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-A-ag2": {"input": "example_problems/room.domain/room-A-ag2.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-A-agdb": {"input": "example_problems/room.domain/room-A-agdb.json", "map_type": "ROOM", "sim_ticks": 3000, "plan_budget_ms": 600},
    "room-B-db1": {"input": "example_problems/room.domain/room-B-db1.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "room-B-db2": {"input": "example_problems/room.domain/room-B-db2.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "room-B-ag1": {"input": "example_problems/room.domain/room-B-ag1.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "room-B-ag2": {"input": "example_problems/room.domain/room-B-ag2.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "room-B-agdb": {"input": "example_problems/room.domain/room-B-agdb.json", "map_type": "ROOM", "sim_ticks": 10000, "plan_budget_ms": 3000},
    "rand-A": {
        "input": "example_problems/random64.domain/rand-A.json",
        "map_type": "RANDOM",
        "sim_ticks": 25000,
        "plan_budget_ms": 250,
    },
    # rand-A-2..rand-A-4 — клоны rand-A (та же карта random-64-64-10, те же
    # 1500 стартов агентов, agentCounter=5, timing) с ДРУГИМ потоком задач:
    # у каждого свой сгенерированный .tasks (иной RNG-seed), см.
    # scripts/generate_rand_A_variants.py. Нужны, чтобы мерить планировщик на
    # нескольких независимых task-сэмплах одной eval-задачи (усреднение шума).
    # НЕ на eval-сервере (не в _TEST_SYSTEM_GROUP_KEYS).
    "rand-A-2": {
        "input": "example_problems/random64.domain/rand-A-2.json",
        "map_type": "RANDOM",
        "sim_ticks": 25000,
        "plan_budget_ms": 250,
    },
    "rand-A-3": {
        "input": "example_problems/random64.domain/rand-A-3.json",
        "map_type": "RANDOM",
        "sim_ticks": 25000,
        "plan_budget_ms": 250,
    },
    "rand-A-4": {
        "input": "example_problems/random64.domain/rand-A-4.json",
        "map_type": "RANDOM",
        "sim_ticks": 25000,
        "plan_budget_ms": 250,
    },
    # rand-B..rand-D — реальные (action_cost, plan_budget)-комбинации из
    # test_system.md, перенесённые на ту же карту random-64-64-10 с N=1500.
    # Полезно отлаживать планировщик на random-карте в условиях каждой из
    # eval-задач, не запуская их.
    "rand-B": {
        # как у fulfill-C / room-B / maze-A
        "input": "example_problems/random64.domain/rand-B.json",
        "map_type": "RANDOM",
        "sim_ticks": 25000,
        "plan_budget_ms": 3000,
    },
    "rand-C": {
        # как у fulfill-B
        "input": "example_problems/random64.domain/rand-C.json",
        "map_type": "RANDOM",
        "sim_ticks": 25000,
        "plan_budget_ms": 900,
    },
    "rand-D": {
        # как у fulfill-A
        "input": "example_problems/random64.domain/rand-D.json",
        "map_type": "RANDOM",
        "sim_ticks": 25000,
        "plan_budget_ms": 5000,
    },
    "maze-B": {
        "input": "example_problems/maze.domain/maze-B.json",
        "map_type": "MAZE",
        "sim_ticks": 4000,
        "plan_budget_ms": 500,
    },
    "maze-A": {
        "input": "example_problems/maze.domain/maze-A.json",
        "map_type": "MAZE",
        "sim_ticks": 5000,
        "plan_budget_ms": 3000,
    },
    # maze-A-*/maze-B-* — variant датасет вокруг eval-задач maze-A/maze-B (та же
    # карта maze-32-32-2, те же старты N=50, agentCounter, timing, delayConfig),
    # меняется ТОЛЬКО поток задач: -1/-2 uniform (разный seed), -3 short-haul,
    # -4 multi-stop 3..5 errand'ов. Тот же (map, N, action_cost) → наследуют
    # MAZE_A/MAZE_B per-test config. Генератор scripts/generate_ab_variants.py.
    # НЕ на eval-сервере (не в _TEST_SYSTEM_GROUP_KEYS) и НЕ в MAZE_MAP_SCENARIOS.
    "maze-A-1": {"input": "example_problems/maze.domain/maze-A-1.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-A-2": {"input": "example_problems/maze.domain/maze-A-2.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-A-3": {"input": "example_problems/maze.domain/maze-A-3.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-A-4": {"input": "example_problems/maze.domain/maze-A-4.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-B-1": {"input": "example_problems/maze.domain/maze-B-1.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-2": {"input": "example_problems/maze.domain/maze-B-2.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-3": {"input": "example_problems/maze.domain/maze-B-3.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-4": {"input": "example_problems/maze.domain/maze-B-4.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    # maze-ab-sys суита (scripts/generate_ab_variants.py --absys): «как тест-система»
    # вокруг maze-A/B — db* = distance-based задачи (бакет-механика официального
    # генератора, B=8), ag* = НОВЫЕ старты агентов + родной eval-близкий поток
    # (A: uniform, B: long-haul R48), agdb = новые старты + distance-based,
    # B-lh1 = сид-ось родного long-haul потока. Наследуют timing эталонов.
    # Группа --scenarios maze-ab-sys; в группу maze НЕ входят (_AB_VARIANT_KEYS).
    "maze-A-db1": {"input": "example_problems/maze.domain/maze-A-db1.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-A-db2": {"input": "example_problems/maze.domain/maze-A-db2.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-A-ag1": {"input": "example_problems/maze.domain/maze-A-ag1.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-A-ag2": {"input": "example_problems/maze.domain/maze-A-ag2.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-A-agdb": {"input": "example_problems/maze.domain/maze-A-agdb.json", "map_type": "MAZE", "sim_ticks": 5000, "plan_budget_ms": 3000},
    "maze-B-lh1": {"input": "example_problems/maze.domain/maze-B-lh1.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-db1": {"input": "example_problems/maze.domain/maze-B-db1.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-db2": {"input": "example_problems/maze.domain/maze-B-db2.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-ag1": {"input": "example_problems/maze.domain/maze-B-ag1.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-ag2": {"input": "example_problems/maze.domain/maze-B-ag2.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    "maze-B-agdb": {"input": "example_problems/maze.domain/maze-B-agdb.json", "map_type": "MAZE", "sim_ticks": 4000, "plan_budget_ms": 500},
    # maze-B EVAL-MATCHED поток (scripts/generate_ab_variants.py --longhaul maze-B 48):
    # публичный maze-example_50.tasks на maze-B (ac5) даёт 337 @eval-ticks+delay20 vs
    # eval 233 (+45%, поток легче скрытого eval); long-haul R>=48 → 224 (−4%, в eval-шуме).
    # Наследует maze-B (MAZE/4000/500). Калибровка: bench_results/task53_maze_b_taskstream_20260713/.
    "iron": {
        "input": "example_problems/iron_harvest.domain/iron.json",
        "map_type": "IRON_HARVEST",
        "sim_ticks": 60000,
        "plan_budget_ms": 3000,
    },
    "orz": {
        "input": "example_problems/game.domain/orz.json",
        "map_type": "GAME",
        "sim_ticks": 40000,
        "plan_budget_ms": 3000,
    },
    "bos": {
        "input": "example_problems/city.domain/bos.json",
        "map_type": "CITY",
        "sim_ticks": 10000,
        "plan_budget_ms": 1500,
    },
    # tunfc-* — прокси fulfill-C на tunnel.map (2 узких прохода): action_cost=10
    # (в JSON agentCounter) + plan_budget_ms=3000 (тайминги fulfill-C). Для
    # быстрой диагностики STEP-коллапса в коридорной топологии. Имя НЕ начинается
    # с "tunnel-" (иначе ломает int(key.split("-")[1]) в TUNNEL_MAP_SCENARIOS).
    # НЕ на eval-сервере (не в _TEST_SYSTEM_GROUP_KEYS). Число = teamSize.
    "tunfc-8": {
        "input": "example_problems/tunnel.domain/tunnel_8_ac10.json",
        "map_type": "SIMPLE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "tunfc-12": {
        "input": "example_problems/tunnel.domain/tunnel_12_ac10.json",
        "map_type": "SIMPLE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "tunfc-18": {
        "input": "example_problems/tunnel.domain/tunnel_18_ac10.json",
        "map_type": "SIMPLE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
    "tunfc-24": {
        "input": "example_problems/tunnel.domain/tunnel_24_ac10.json",
        "map_type": "SIMPLE",
        "sim_ticks": 10000,
        "plan_budget_ms": 3000,
    },
}

SCENARIOS: dict[str, tuple[str, str]] = {
    "random-100": ("example_problems/random32.domain/random_32_32_20_100.json", "RANDOM"),
    "random-200": ("example_problems/random32.domain/random_32_32_20_200.json", "RANDOM"),
    "random-300": ("example_problems/random32.domain/random_32_32_20_300.json", "RANDOM"),
    "random-400": ("example_problems/random32.domain/random_32_32_20_400.json", "RANDOM"),
    "random-500": ("example_problems/random32.domain/random_32_32_20_500.json", "RANDOM"),
    "random-600": ("example_problems/random32.domain/random_32_32_20_600.json", "RANDOM"),
    "random-700": ("example_problems/random32.domain/random_32_32_20_700.json", "RANDOM"),
    "random-800": ("example_problems/random32.domain/random_32_32_20_800.json", "RANDOM"),
    "random-1": ("example_problems/random32.domain/random_1_agent.json", "RANDOM"),
    "random64-1": (_RANDOM64_1, "RANDOM"),
    "random64-100": (_RANDOM64_100, "RANDOM"),
    "random64-200": (_RANDOM64_200, "RANDOM"),
    "random64-300": (_RANDOM64_300, "RANDOM"),
    "random64-400": (_RANDOM64_400, "RANDOM"),
    "random64-500": (_RANDOM64_500, "RANDOM"),
    "random64-600": (_RANDOM64_600, "RANDOM"),
    "random64-700": (_RANDOM64_700, "RANDOM"),
    "random64-800": (_RANDOM64_800, "RANDOM"),
    "random64-1000": (_RANDOM64_1000, "RANDOM"),
    "random64-1500": (_RANDOM64_1500, "RANDOM"),
    "random64-2000": (_RANDOM64_2000, "RANDOM"),
    "random64-2500": (_RANDOM64_2500, "RANDOM"),
    "random64-3000": (_RANDOM64_3000, "RANDOM"),
    "random64-3500": (_RANDOM64_3500, "RANDOM"),
    "simple-1": ("example_problems/simple.domain/simple_1.json", "SIMPLE"),
    "simple-2": ("example_problems/simple.domain/simple_2.json", "SIMPLE"),
    "simple-3": ("example_problems/simple.domain/simple_3.json", "SIMPLE"),
    "simple-4": ("example_problems/simple.domain/simple_4.json", "SIMPLE"),
    "simple-5": ("example_problems/simple.domain/simple_5.json", "SIMPLE"),
    "simple-6": ("example_problems/simple.domain/simple_6.json", "SIMPLE"),
    "simple-7": ("example_problems/simple.domain/simple_7.json", "SIMPLE"),
    "simple-8": ("example_problems/simple.domain/simple_8.json", "SIMPLE"),
    "simple-9": ("example_problems/simple.domain/simple_9.json", "SIMPLE"),
    "tunnel-2": ("example_problems/tunnel.domain/tunnel_2.json", "SIMPLE"),
    "tunnel-4": ("example_problems/tunnel.domain/tunnel_4.json", "SIMPLE"),
    "tunnel-8": ("example_problems/tunnel.domain/tunnel_8.json", "SIMPLE"),
    "tunnel-10": ("example_problems/tunnel.domain/tunnel_10.json", "SIMPLE"),
    "tunnel-12": ("example_problems/tunnel.domain/tunnel_12.json", "SIMPLE"),
    "tunnel-14": ("example_problems/tunnel.domain/tunnel_14.json", "SIMPLE"),
    "tunnel-16": ("example_problems/tunnel.domain/tunnel_16.json", "SIMPLE"),
    "tunnel-18": ("example_problems/tunnel.domain/tunnel_18.json", "SIMPLE"),
    "tunnel-20": ("example_problems/tunnel.domain/tunnel_20.json", "SIMPLE"),
    "tunnel-22": ("example_problems/tunnel.domain/tunnel_22.json", "SIMPLE"),
    "tunnel-24": ("example_problems/tunnel.domain/tunnel_24.json", "SIMPLE"),
    "tunnel-26": ("example_problems/tunnel.domain/tunnel_26.json", "SIMPLE"),
    "tunnel-28": ("example_problems/tunnel.domain/tunnel_28.json", "SIMPLE"),
    "city": ("example_problems/city.domain/bos-example_600.json", "CITY"),
    "game": ("example_problems/game.domain/orz-example_1800.json", "GAME"),
    "room-1": (_ROOM_1, "ROOM"),
    "room-100": (_ROOM_100, "ROOM"),
    "room-150": (_ROOM_150, "ROOM"),
    "room-250": (_ROOM_250, "ROOM"),
    "room-300": (_ROOM_300, "ROOM"),
    "room-400": (_ROOM_400, "ROOM"),
    "room-500": (_ROOM_500, "ROOM"),
    "room-600": (_ROOM_600, "ROOM"),
    "room-700": (_ROOM_700, "ROOM"),
    "room-800": (_ROOM_800, "ROOM"),
    "maze-1": (_MAZE_1, "MAZE"),
    "maze-40": (_MAZE_40, "MAZE"),
    "maze-50": (_MAZE_50, "MAZE"),
    "maze-80": (_MAZE_80, "MAZE"),
    "maze-120": (_MAZE_120, "MAZE"),
    "maze-160": (_MAZE_160, "MAZE"),
    "maze-200": (_MAZE_200, "MAZE"),
    "maze-300": (_MAZE_300, "MAZE"),
    "maze-400": (_MAZE_400, "MAZE"),
    "maze-500": (_MAZE_500, "MAZE"),
    "maze-600": (_MAZE_600, "MAZE"),
    "iron-10000": (_IRON_10K, "IRON_HARVEST"),
}

# Тест-системные сценарии (`maze-A`, `iron`, ...) — те же ключи, что в
# test_system.md. Регистрируем их в SCENARIOS, чтобы работало
# `--scenarios maze-A maze-B iron`. Конкретные timing-параметры читаются из
# TEST_SYSTEM_PARAMS в run_benchmark_matrix / simulate_cell.
for _ts_key, _ts_cfg in TEST_SYSTEM_PARAMS.items():
    SCENARIOS[_ts_key] = (_ts_cfg["input"], _ts_cfg["map_type"])

RANDOM_TEAM_SIZE_SCENARIOS = [
    "random-100",
    "random-200",
    "random-300",
    "random-400",
    "random-500",
    "random-600",
    "random-700",
    "random-800",
]

SIMPLE_TEAM_SIZE_SCENARIOS = [f"simple-{n}" for n in range(1, 10)]

RANDOM64_TEAM_SIZE_SCENARIOS = [
    "random64-100",
    "random64-200",
    "random64-300",
    "random64-400",
    "random64-500",
    "random64-600",
    "random64-700",
    "random64-800",
    "random64-1000",
    "random64-1500",
    "random64-2000",
    "random64-2500",
    "random64-3000",
    "random64-3500",
]

# Stress presets for guidance / congestion (см. solution/optimize_guidance_map_prompt.md).
HIGH_LOAD_GUIDANCE_SCENARIOS: tuple[str, ...] = (
    "room-250",
    "maze-80",
    "maze-120",
    "maze-160",
    "maze-200",
    "maze-300",
    "maze-400",
    "random64-500",
)

# Группа `test-system` — задачи, реально присутствующие на eval-сервере
# (см. solution/readme/test_system.md). rand-B..rand-D лежат в
# TEST_SYSTEM_PARAMS ради дефолтных timing-параметров, но в группу не
# попадают, поэтому ключи перечислены явно.
_TEST_SYSTEM_GROUP_KEYS = [
    "fulfill-C",
    "fulfill-B",
    "fulfill-A",
    "room-B",
    "room-A",
    "rand-A",
    "maze-B",
    "maze-A",
    "iron",
    "orz",
    "bos",
]

# Map-type smoke-группы (см. solution/readme/tooling/run_remote.md): одно имя
# раскрывается в набор карт одного класса. Используются как `--scenarios simple`
# (или `--scenario simple`). Всегда гоняем с `--steps 10000 --threads 1`.
SIMPLE_MAP_SCENARIOS = [f"simple-{i}" for i in range(1, 9)]  # simple-1..simple-8
TUNNEL_MAP_SCENARIOS = sorted(
    [key for key in SCENARIOS if key.startswith("tunnel-")],
    key=lambda key: int(key.split("-")[1]),
)  # все tunnel-* (tunnel-2..tunnel-28)


def _map_sweep_sort_key(scenario_key: str):
    """A/B-эталоны первыми, затем team-size sweep по возрастанию N."""
    suffix = scenario_key.split("-", 1)[1]
    return (1, int(suffix)) if suffix.isdigit() else (0, suffix)


# maze-A-*/maze-B-*/room-A-*/room-B-* — variant датасет (scripts/generate_ab_variants.py).
# В авто-группы maze/room/dense НЕ включаем (как _RAND_VARIANT_KEYS для rand):
# запускаются только по явному имени или через группу `ab`, чтобы не менять
# размер существующих групп.
_AB_VARIANT_KEYS = {
    f"maze-{ab}-{n}" for ab in ("A", "B") for n in (1, 2, 3, 4)
} | {
    f"room-{ab}-{n}" for ab in ("A", "B") for n in (1, 2, 3, 4)
} | {
    f"{fam}-{ab}-{sfx}" for fam in ("maze", "room") for ab in ("A", "B")
    for sfx in ("db1", "db2", "ag1", "ag2", "agdb", "lh1")
}

# Все maze-/room-сценарии (эталоны maze-A/B, room-A/B + team-size sweep'ы
# maze-/room-example_*) одним именем — как simple/tunnel/dense.
MAZE_MAP_SCENARIOS = sorted(
    [key for key in SCENARIOS if key.startswith("maze-") and key not in _AB_VARIANT_KEYS],
    key=_map_sweep_sort_key,
)
ROOM_MAP_SCENARIOS = sorted(
    [key for key in SCENARIOS if key.startswith("room-") and key not in _AB_VARIANT_KEYS],
    key=_map_sweep_sort_key,
)
# rand-A/B/C/D (eval rand-A + dense-клоны по action_cost/budget). rand-A-2..-4
# (клоны rand-A с другим потоком задач) в sweep НЕ включаем — они запускаются
# только по явному имени, чтобы не менять размер групп `rand`/`dense`.
_RAND_VARIANT_KEYS = {"rand-A-2", "rand-A-3", "rand-A-4"}
RAND_MAP_SCENARIOS = sorted(
    [key for key in SCENARIOS if key.startswith("rand-") and key not in _RAND_VARIANT_KEYS],
    key=_map_sweep_sort_key,
)

# `dense` = ВСЕ малые карты разом (simple + tunnel + maze + room + rand) — единый
# прогон малых тестов одним именем. (Раньше dense = только maze-A/B + room-A/B +
# rand-A/B/C/D; расширено по запросу — теперь это полный малый набор.)
DENSE_MAP_SCENARIOS = (
    SIMPLE_MAP_SCENARIOS
    + TUNNEL_MAP_SCENARIOS
    + MAZE_MAP_SCENARIOS
    + ROOM_MAP_SCENARIOS
    + RAND_MAP_SCENARIOS
)

# Дефолт plan_budget_ms (planCommTimeLimit, мс) для ОБЫЧНЫХ карт (simple/tunnel
# и т.п.), у которых нет табличного значения. Тест-системные карты берут свой
# budget из TEST_SYSTEM_PARAMS и этот дефолт не затрагивает.
DEFAULT_PLAN_BUDGET_MS = 1000

SCENARIO_GROUPS: dict[str, list[str]] = {
    "all": sorted(SCENARIOS.keys()),
    "high-load": list(HIGH_LOAD_GUIDANCE_SCENARIOS),
    "random-team": list(RANDOM_TEAM_SIZE_SCENARIOS),
    "simple-team": list(SIMPLE_TEAM_SIZE_SCENARIOS),
    "random64-team": list(RANDOM64_TEAM_SIZE_SCENARIOS),
    "test-system": list(_TEST_SYSTEM_GROUP_KEYS),
    # Map-type smoke-наборы (--scenarios simple|tunnel|maze|room|rand|dense).
    # dense = объединение всех малых (simple+tunnel+maze+room+rand).
    "simple": list(SIMPLE_MAP_SCENARIOS),
    "tunnel": list(TUNNEL_MAP_SCENARIOS),
    "maze": list(MAZE_MAP_SCENARIOS),
    "room": list(ROOM_MAP_SCENARIOS),
    "rand": list(RAND_MAP_SCENARIOS),
    "dense": list(DENSE_MAP_SCENARIOS),
    # A/B variant-датасет (эталон + 4 варианта на тест): для EPIBTX-ресёрча вокруг
    # maze-A/B, room-A/B. `ab` = все 20 (4 эталона + 16 вариантов).
    "maze-ab": ["maze-A"] + [f"maze-A-{n}" for n in (1, 2, 3, 4)]
             + ["maze-B"] + [f"maze-B-{n}" for n in (1, 2, 3, 4)],
    # maze-ab-sys — суита «как тест-система» вокруг maze-A/B (16 сценариев):
    # эталоны + сид-оси задач (uniform -1/-2 у A, long-haul lh1 + uniform -1 у B)
    # + distance-based (db*, официальная бакет-механика) + новые старты агентов
    # (ag*, agdb). Генератор: scripts/generate_ab_variants.py --absys. Гонять с
    # --eval-ticks --delay-scale 20 (eval-match рецепт maze, task53).
    "maze-ab-sys": [
        "maze-A", "maze-A-1", "maze-A-2", "maze-A-db1", "maze-A-db2",
        "maze-A-ag1", "maze-A-ag2", "maze-A-agdb",
        "maze-B", "maze-B-lh1", "maze-B-1", "maze-B-db1", "maze-B-db2",
        "maze-B-ag1", "maze-B-ag2", "maze-B-agdb",
    ],
    # room-ab-sys — зеркало maze-ab-sys для room-A/B (16 сценариев): эталоны +
    # сид-оси родного eval-match short-haul потока (-1/-2) + distance-based (db*)
    # + новые старты (ag*, agdb). Гонять с --eval-ticks (delay room = scale 1).
    "room-ab-sys": [
        "room-A", "room-A-1", "room-A-2", "room-A-db1", "room-A-db2",
        "room-A-ag1", "room-A-ag2", "room-A-agdb",
        "room-B", "room-B-1", "room-B-2", "room-B-db1", "room-B-db2",
        "room-B-ag1", "room-B-ag2", "room-B-agdb",
    ],
    "room-ab": ["room-A"] + [f"room-A-{n}" for n in (1, 2, 3, 4)]
             + ["room-B"] + [f"room-B-{n}" for n in (1, 2, 3, 4)],
    "ab": (
        ["maze-A"] + [f"maze-A-{n}" for n in (1, 2, 3, 4)]
        + ["maze-B"] + [f"maze-B-{n}" for n in (1, 2, 3, 4)]
        + ["room-A"] + [f"room-A-{n}" for n in (1, 2, 3, 4)]
        + ["room-B"] + [f"room-B-{n}" for n in (1, 2, 3, 4)]
    ),
}

ALL_PLANNERS = [
    "DEFAULT",
    "PIBT",
    "CAUSAL_PIBT",
    "PIBT_TF",
    "EPIBT",
    "EPIBT_LNS",
    "PEPIBT_LNS",
    "EPIBT2",
    "EPIBT2_LNS",
    "EPIBT5",
    "EPIBT5_LNS",
    "EPIBT6",
    "EPIBT6_LNS",
    "EPIBT7",
    "EPIBT7_LNS",
    "EPIBT8",
    "EPIBT8_LNS",
    "EPIBT10",
    "EPIBT10_LNS",
    "EPIBT11",
    "EPIBT11_LNS",
    "EPIBT12",
    "EPIBT12_LNS",
    "EPIBT13",
    "EPIBT13_LNS",
    "EPIBT14",
    "EPIBT14_LNS",
    "EPIBT15",
    "EPIBT15_LNS",
    "EPIBT16",
    "EPIBT16_LNS",
    "EPIBT17",
    "EPIBT17_LNS",
    "EPIBT18",
    "EPIBT19",
    "EPIBT20",
    "EPIBT21",
    "EPIBT22",
    "EPIBT23",
    "EPIBT24",
    "EPIBT25",
    "EPIBT26",
    "EPIBT27",
    "EPIBT28",
    "EPIBT29",
    "EPIBT30",
    "EPIBT31",
    "EPIBT32",
    "EPIBT33",
    "EPIBT34",
    "EPIBT35",
    "EPIBT36",
    "EPIBT37",
    "EPIBTX",
    "EPIBTX_LNS",
    "PEPIBTX_LNS",
    "PEPIBTX",
    "EPIBTX2",
    "EPIBTX37",
    "EPIBTX36",
    "EPIBTX35",
    "EPIBTX34",
    "EPIBTX33",
    "EPIBTX32",
    "EPIBTX31",
    "EPIBTX30",
    "EPIBTX29",
    "EPIBTX28",
    "EPIBTX27",
    "EPIBTX26",
    "EPIBTX25",
    "EPIBTX24",
    "EPIBTX23",
    "EPIBTX22",
    "EPIBTX21",
    "EPIBTX20",
    "EPIBTX19",
    "EPIBTX18",
    "EPIBTX17",
    "EPIBTX16",
    "EPIBTX15",
    "EPIBTX14",
    "EPIBTX13",
    "EPIBTX12",
    "EPIBTX11",
    "EPIBTX10",
    "EPIBTX8",
    "EPIBTX7",
    "EPIBTX6",
    "EPIBTX5",
    "EPIBTX2_LNS",
    "EPIBTX_MICRO",
    "PEPIBTX_MICRO_LNS",
    "MSEPIBTX",
    "MSEPIBTX_LNS",
    "MSEPIBTX_LNS2",
    "MSEPIBTX_LNS3",
    "PMSEPIBTX_LNS",
    "PMSEPIBTX_LNS2",
    "PMSEPIBTX_LNS3",
    "TFOG_PIBT",
    "TFOG_EPIBT",
    "TFOG_EPIBTX",
    "TICK_DIJKSTRA",
    "EPIBTX_ASTAR",
]
# Sentinel «CONFIG»: не выставлять соответствующий LORR_* env var,
# бинарник возьмёт значение из kDefaults (solution/src/utils/config.hpp).
# Доступно для всех слоёв (planner/scheduler/guidance/executor/
# micro_planner) — позволяет запустить бенч без флагов и получить ту же
# конфигурацию, что бинарник берёт на eval-сервере (где env vars не
# выставляются).
CONFIG_DEFAULT = "CONFIG"

ALL_SCHEDULERS = [CONFIG_DEFAULT, "DEFAULT", "GREEDY", "MULTI_GREEDY", "HUNGARIAN_GREEDY",
                  "TOPK_HUNGARIAN_GREEDY", "COMPONENT_TOPK_HUNGARIAN", "SSP_GREEDY", "LNS", "LNS2"]
ALL_GUIDANCES = [CONFIG_DEFAULT, "DISABLE", "ENABLE", "FILE", "PROGRAM"]
ALL_MICRO_PLANNERS = [CONFIG_DEFAULT, "DISABLE", "ENABLE"]

# Планировщики, у которых глубина EPIBT-операции имеет смысл. Для остальных
# (DEFAULT/PIBT/CAUSAL_PIBT/PIBT_TF) LORR_EPIBT_DEPTH игнорируется биндом.
EPIBT_FAMILY_PLANNERS = {
    "EPIBT",
    "EPIBT_LNS",
    "PEPIBT_LNS",
    "EPIBT2",
    "EPIBT2_LNS",
    "EPIBT5",
    "EPIBT5_LNS",
    "EPIBT6",
    "EPIBT6_LNS",
    "EPIBT7",
    "EPIBT7_LNS",
    "EPIBT8",
    "EPIBT8_LNS",
    "EPIBT10",
    "EPIBT10_LNS",
    "EPIBT11",
    "EPIBT11_LNS",
    "EPIBT12",
    "EPIBT12_LNS",
    "EPIBT13",
    "EPIBT13_LNS",
    "EPIBT14",
    "EPIBT14_LNS",
    "EPIBT15",
    "EPIBT15_LNS",
    "EPIBT16",
    "EPIBT16_LNS",
    "EPIBT17",
    "EPIBT17_LNS",
    "EPIBT18",
    "EPIBT19",
    "EPIBT20",
    "EPIBT21",
    "EPIBT22",
    "EPIBT23",
    "EPIBT24",
    "EPIBT25",
    "EPIBT26",
    "EPIBT27",
    "EPIBT28",
    "EPIBT29",
    "EPIBT30",
    "EPIBT31",
    "EPIBT32",
    "EPIBT33",
    "EPIBT34",
    "EPIBT35",
    "EPIBT36",
    "EPIBT37",
    "EPIBTX",
    "EPIBTX_LNS",
    "PEPIBTX_LNS",
    "PEPIBTX",
    "EPIBTX2",
    "EPIBTX37",
    "EPIBTX36",
    "EPIBTX35",
    "EPIBTX34",
    "EPIBTX33",
    "EPIBTX32",
    "EPIBTX31",
    "EPIBTX30",
    "EPIBTX29",
    "EPIBTX28",
    "EPIBTX27",
    "EPIBTX26",
    "EPIBTX25",
    "EPIBTX24",
    "EPIBTX23",
    "EPIBTX22",
    "EPIBTX21",
    "EPIBTX20",
    "EPIBTX19",
    "EPIBTX18",
    "EPIBTX17",
    "EPIBTX16",
    "EPIBTX15",
    "EPIBTX14",
    "EPIBTX13",
    "EPIBTX12",
    "EPIBTX11",
    "EPIBTX10",
    "EPIBTX8",
    "EPIBTX7",
    "EPIBTX6",
    "EPIBTX5",
    "EPIBTX2_LNS",
    "EPIBTX_MICRO",
    "PEPIBTX_MICRO_LNS",
    "MSEPIBTX",
    "MSEPIBTX_LNS",
    "MSEPIBTX_LNS2",
    "MSEPIBTX_LNS3",
    "PMSEPIBTX_LNS",
    "PMSEPIBTX_LNS2",
    "PMSEPIBTX_LNS3",
    # TFOG_EPIBT[X] внутри запускают EPIBT/EPIBTX-solver, поэтому LORR_EPIBT_DEPTH
    # влияет на горизонт операций. Включаем в семью, чтобы синтаксис
    # TFOG_EPIBT(N) / TFOG_EPIBTX(N) парсился и пробрасывал depth.
    "TFOG_EPIBT",
    "TFOG_EPIBTX",
    # TICK_DIJKSTRA читает depth через get_config().planner.epibt.depth и
    # умножает на action_cost = time_slots_ (= T_max окна).
    "TICK_DIJKSTRA",
    "EPIBTX_ASTAR",
}

# Планировщики, которые принимают расширенный синтаксис NAME(depth,lambda,decay)
# (см. solution/src/planner/epibt15/epibt15.cpp::resolve_hm_lambda/decay).
EPIBT15_FAMILY_PLANNERS = {
    "EPIBT15",
    "EPIBT15_LNS",
}

_PLANNER_SPEC_RE = re.compile(
    r"^([A-Z0-9_]+)"
    r"(?:\((\d+)(?:,([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?),"
    r"([+-]?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?))?\))?$"
)


def parse_planner_spec(
    spec: str,
) -> tuple[str, int | None, float | None, float | None]:
    """Парсит спецификацию планировщика.

    Форматы:
      * `PIBT`                       -> ("PIBT", None, None, None)
      * `EPIBT(4)`                   -> ("EPIBT", 4, None, None)
      * `EPIBT15(6,1.0,0.95)`        -> ("EPIBT15", 6, 1.0, 0.95)
      * `EPIBT15_LNS(6,0.3,0.99)`    -> ("EPIBT15_LNS", 6, 0.3, 0.99)

    `lambda`/`decay` допустимы только для EPIBT15-family (EPIBT15, EPIBT15_LNS);
    они уезжают в env LORR_EPIBT15_HM_LAMBDA / LORR_EPIBT15_HM_DECAY
    при запуске бинарника. Без них бинарь использует дефолты из C++ (0.5 / 0.99).

    Валидация: base ∈ ALL_PLANNERS; depth разрешён только для EPIBT-family;
    lambda/decay — только для EPIBT15-family. Бросаем
    `argparse.ArgumentTypeError`, чтобы сообщение попало в stderr (argparse
    глотает текст обычного ValueError).
    """
    spec_stripped = spec.strip()
    if spec_stripped == CONFIG_DEFAULT:
        # Sentinel: не выставлять LORR_PLANNER, использовать kDefaults.
        return (CONFIG_DEFAULT, None, None, None)
    m = _PLANNER_SPEC_RE.match(spec_stripped)
    if not m:
        raise argparse.ArgumentTypeError(
            f"невалидная спецификация планировщика: {spec!r}. "
            "Ожидается NAME, NAME(N) или NAME(N,LAMBDA,DECAY), "
            "напр. EPIBT, EPIBT(4) или EPIBT15(6,1.0,0.95)."
        )
    base = m.group(1)
    depth_str = m.group(2)
    lambda_str = m.group(3)
    decay_str = m.group(4)
    if base not in ALL_PLANNERS:
        raise argparse.ArgumentTypeError(
            f"неизвестный планировщик {base!r}. Известные: {', '.join(ALL_PLANNERS)}."
        )
    depth: int | None = None
    if depth_str is not None:
        depth = int(depth_str)
        if depth <= 0:
            raise argparse.ArgumentTypeError(
                f"EPIBT depth должен быть положительным целым, получено: {depth}."
            )
        if base not in EPIBT_FAMILY_PLANNERS:
            raise argparse.ArgumentTypeError(
                f"глубина {spec!r}: {base} — не EPIBT-family, "
                "LORR_EPIBT_DEPTH на него не влияет."
            )
    hm_lambda: float | None = None
    hm_decay: float | None = None
    if lambda_str is not None:
        if base not in EPIBT15_FAMILY_PLANNERS:
            raise argparse.ArgumentTypeError(
                f"параметры lambda/decay в {spec!r}: {base} не принимает их. "
                "Расширенный синтаксис NAME(depth,lambda,decay) поддерживается "
                f"только для: {', '.join(sorted(EPIBT15_FAMILY_PLANNERS))}."
            )
        hm_lambda = float(lambda_str)
        hm_decay = float(decay_str)
    return base, depth, hm_lambda, hm_decay


def darwin_cmake_extra(repo: Path) -> list[str]:
    # На macOS FindBoost-модуль из Homebrew'ского Boost (1.69+) игнорирует
    # Boost_ROOT, если не отключить CMake'овский BoostConfig.cmake. Даём
    # Boost_ROOT=$(brew --prefix boost) и отключаем автодетект.
    if sys.platform != "darwin":
        return []
    brew = shutil.which("brew")
    if not brew:
        return []
    try:
        boost = subprocess.run(
            [brew, "--prefix", "boost"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (subprocess.CalledProcessError, FileNotFoundError):
        return []
    return [
        "-DBoost_NO_BOOST_CMAKE=ON",
        f"-DBoost_ROOT={boost}",
    ]


def configure_build(
    repo: Path,
    build_dir: Path,
    logf,
    extra_cmake: list[str] | None = None,
) -> None:
    extra = darwin_cmake_extra(repo)
    cmd = [
        "cmake",
        "-B",
        str(build_dir),
        "-S",
        str(repo),
        "-DCMAKE_BUILD_TYPE=Release",
        "-DBUILD_TESTS=OFF",
        # LORR_ENABLE_ASSERT — отдельный CMake option() (см. CMakeLists.txt). Логирование:
        # бенч собирает на уровне DEBUG (-DLORR_LOG_LEVEL=4) → DEBUG_LOG (примитивы планера +
        # verbose greedy-scheduler) в run_*.log для анализа. Отключить на прогон — флаг
        # --no-debug (→ -DLORR_LOG_LEVEL=0, перекрывает ниже через extra_cmake).
        # LORR_PLANNER/SCHEDULER/GUIDANCE/EXECUTOR/EPIBT_DEPTH/THREADS/... — все runtime
        # через env (см. config.hpp::build_from_env). Одна сборка обслуживает всю матрицу.
        "-DLORR_ENABLE_ASSERT=ON",
        "-DLORR_LOG_LEVEL=4",
        *extra,
        *(extra_cmake or []),
    ]
    logf.write("$ " + " ".join(cmd) + "\n")
    logf.flush()
    subprocess.run(
        cmd,
        check=True,
        cwd=str(repo),
        stdout=logf,
        stderr=subprocess.STDOUT,
        text=True,
    )


def build(repo: Path, build_dir: Path, logf, parallel_compile_jobs: int) -> None:
    j = max(1, parallel_compile_jobs)
    cmd = ["cmake", "--build", str(build_dir), f"-j{j}"]
    logf.write("$ " + " ".join(cmd) + "\n")
    logf.flush()
    subprocess.run(
        cmd,
        check=True,
        cwd=str(repo),
        stdout=logf,
        stderr=subprocess.STDOUT,
        text=True,
    )


def count_segments_and_durations(
    actual_paths,
) -> tuple[int, int, int, int, int, int, int, int, int, int]:
    """Per action type: segment count and sum of segment durations (simulator ticks)."""
    fc = rc = cc = wc = tc = 0
    fd = rd = cd = wd = td = 0
    if not actual_paths:
        return fc, rc, cc, wc, tc, fd, rd, cd, wd, td
    blob = json.dumps(actual_paths)
    for ch, d_s in ACTION_PAIR_RE.findall(blob):
        d = int(d_s)
        if ch == "F":
            fc += 1
            fd += d
        elif ch == "R":
            rc += 1
            rd += d
        elif ch == "C":
            cc += 1
            cd += d
        elif ch == "W":
            wc += 1
            wd += d
        elif ch == "T":
            tc += 1
            td += d
    return fc, rc, cc, wc, tc, fd, rd, cd, wd, td


def _avg_ms_from_json_field(data: dict, key: str) -> str:
    """Среднее по списку времён (`plannerTimes`/`schedulerTimes`/`executorTimes`).

    Lifelong сейчас пишет только `plannerTimes` (см. CompetitionSystem.cpp);
    остальные ключи парсятся «вперёд» — если/когда инструментирование
    добавит их в out.json, CSV подхватит автоматически без правок.
    """
    pt = data.get(key)
    if not pt or not isinstance(pt, list) or len(pt) == 0:
        return ""
    try:
        xs = [float(x) for x in pt]
        return f"{sum(xs) / len(xs):.6f}"
    except (TypeError, ValueError):
        return ""


def avg_planner_ms_from_json(data: dict) -> str:
    return _avg_ms_from_json_field(data, "plannerTimes")


def _format_hm_param(value: float) -> str:
    """Компактное форматирование lambda/decay для tag/CSV: '1.0', '0.95', '0.0001'."""
    text = f"{value:.6g}"
    if "." not in text and "e" not in text and "E" not in text:
        text += ".0"
    return text


_ENV_KEY_SHORT_NAMES: dict[str, str] = {
    "LORR_EPIBT17_HM_AGG": "agg",
    "LORR_EPIBT17_HM_CAP_RATIO": "cap",
    "LORR_EPIBT17_HM_LAMBDA": "l17",
    "LORR_EPIBT17_HM_DECAY": "dc17",
    "LORR_EPIBT15_HM_LAMBDA": "l15",
    "LORR_EPIBT15_HM_DECAY": "dc15",
    "LORR_EPIBT18_EARLY_HIT_BONUS": "ehb18",
    "LORR_EPIBT21_ALPHA": "alpha21",
    "LORR_EPIBT21_K_RADIUS": "kr21",
    "LORR_EPIBT23_IDLE_TAIL_PENALTY": "itp23",
    "LORR_EPIBT23_F_STREAK_BONUS": "fsb23",
    "LORR_EPIBT24_SQRT_SCALE": "ssc24",
    "LORR_EPIBT25_SQRT_SCALE": "ssc25",
    "LORR_EPIBT25_EARLY_HIT_BONUS": "ehb25",
    "LORR_EPIBT26_LOG_SCALE": "lsc26",
    "LORR_EPIBT27_LOG_SCALE": "lsc27",
    "LORR_EPIBT28_CBRT_SCALE": "csc28",
    "LORR_EPIBT29_LOG2_SCALE": "lsc29",
    "LORR_EPIBT30_LOG3_SCALE": "lsc30",
    "LORR_EPIBT31_LOG2_SCALE": "lsc31",
    "LORR_EPIBT31_ALPHA":      "alpha31",
    "LORR_EPIBT31_K_RADIUS":   "kr31",
    "LORR_EPIBT32_LOG2_SCALE": "lsc32",
    "LORR_EPIBT33_LOG2_SCALE": "lsc33",
    "LORR_EPIBT33_ALPHA":      "alpha33",
    "LORR_EPIBT33_K_RADIUS":   "kr33",
    "LORR_EPIBT34_HM_LAMBDA":  "l34",
    "LORR_EPIBT34_HM_DECAY":   "dc34",
    "LORR_EPIBT34_LOG2_SCALE": "lsc34",
    "LORR_EPIBT35_HM_LAMBDA":  "l35",
    "LORR_EPIBT35_HM_DECAY":   "dc35",
    "LORR_EPIBT35_LOG2_SCALE": "lsc35",
    "LORR_EPIBT36_HM_LAMBDA":  "l36",
    "LORR_EPIBT36_HM_DECAY":   "dc36",
    "LORR_EPIBT37_HM_LAMBDA":  "l37",
    "LORR_EPIBT37_HM_DECAY":   "dc37",
    "LORR_EPIBTX_DIJKSTRA_LAMBDA": "djl",
    "LORR_EPIBTX_STUCK_LAMBDA": "stl",
    "LORR_EPIBTX_STUCK_DECAY": "std",
    "LORR_EPIBTX_STUCK_WAIT_WEIGHT": "stw",
    "LORR_EPIBTX_STUCK_NOPROGRESS_WEIGHT": "stnp",
    "LORR_EPIBTX_STUCK_RANDOM_ONLY": "stro",
    "LORR_EPIBTX_STUCK_COLLECT_MODE": "stcm",
    "LORR_EPIBTX_STUCK_THRESHOLD": "stthr",
    "LORR_EPIBTX_STUCK_APPLY_MODE": "stam",
    "LORR_EPIBTX_STUCK_SIGNAL_MODE": "stsm",
    "LORR_EPIBTX_STUCK_PATH_MODE": "stpm",
    "LORR_EPIBTX_STUCK_POST_COMPRESS": "stpc",
    "LORR_EPIBTX_STUCK_DECAY_MODE": "stdm",
    "LORR_EPIBTX_STUCK_ADD_MODE": "stadd",
    "LORR_EPIBTX_STUCK_CAP": "stcap",
    "LORR_EPIBTX_STUCK_RADIUS": "strad",
    "LORR_EPIBTX_STUCK_RADIUS_FALLOFF": "strfo",
    "LORR_EPIBTX_STUCK_STREAK_SCALE": "stss",
    "LORR_EPIBTX_STUCK_STREAK_CAP": "stsc",
    "LORR_EPIBTX_STUCK_NORM_MODE": "stnm",
    "LORR_EPIBTX_STUCK_NORM_REF": "stnr",
    "LORR_EPIBTX_HINDRANCE_LAMBDA": "hinl",
    "LORR_EPIBTX_HINDRANCE_TIEBREAK": "hintb",
    "LORR_PEPIBTX_LNS_REGRET_ORDER": "regord",
    "LORR_PEPIBTX_LNS_RANDWALK": "rwalk",
    "LORR_PEPIBTX_LNS_SKIP_ON_BEST": "skipbest",
    "LORR_EPIBTX_LNS_SKIP_ON_BEST": "eskipbest",
    "LORR_EPIBTX_ADMISSION_LAMBDA": "adml",
    "LORR_EPIBTX_ADMISSION_THR": "admthr",
    "LORR_EPIBTX_ADMISSION_WINDOW": "admwin",
    "LORR_EPIBTX_ADMISSION_STUCK_THR": "admstk",
    "LORR_EPIBTX_PRIORITY_FIELD_TURNERS_ONLY": "pfturn",
    "LORR_EPIBTX_F_EDGE_MASK_JUNCTION": "fejunc",
    "LORR_EPIBTX_F_EDGE_MASK_DENSE": "fedense",
    "LORR_EPIBT_DEPTH": "depth",
    "LORR_EPIBT_REVISIT": "rev",
    "LORR_GREEDY_SOURCE_WEIGHT": "sw",
    "LORR_MULTI_GREEDY_QUEUE_DEPTH":  "qd",
    "LORR_MULTI_GREEDY_SOURCE_WEIGHT": "msw",
    "LORR_HUNGARIAN_GREEDY_SOURCE_WEIGHT":  "hsw",
    "LORR_HUNGARIAN_GREEDY_THRESHOLD":      "hthr",
    "LORR_HUNGARIAN_GREEDY_STABILITY_BONUS": "hgsb",
    "LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT":    "thsw",
    "LORR_TOPK_HUNGARIAN_THRESHOLD":        "ththr",
    "LORR_TOPK_HUNGARIAN_K":                "thk",
    "LORR_SSP_GREEDY_SOURCE_WEIGHT":        "ssw",
    "LORR_SSP_GREEDY_THRESHOLD":            "sthr",
    "LORR_SSP_GREEDY_K":                    "sk",
    "LORR_LNS_SOURCE_WEIGHT":               "lsw",
    "LORR_LNS_MAX_ITERS":                   "lmi",
    "LORR_LNS_SWAP_FRACTION":               "lsf",
    "LORR_LNS_INITIAL_SOLVER":              "lis",
    "LORR_LNS_INITIAL_HUNGARIAN_THRESHOLD": "liht",
    "LORR_LNS_OBJECTIVE":                   "lo",
    "LORR_LNS_DESTROY_MAX_ITERS":           "ldmi",
    "LORR_LNS2_SOURCE_WEIGHT":               "l2sw",
    "LORR_LNS2_MAX_ITERS":                   "l2mi",
    "LORR_LNS2_SWAP_FRACTION":               "l2sf",
    "LORR_LNS2_INITIAL_SOLVER":              "l2is",
    "LORR_LNS2_INITIAL_HUNGARIAN_THRESHOLD": "l2iht",
    "LORR_LNS2_OBJECTIVE":                   "l2o",
    "LORR_LNS2_MODE":                        "l2m",
    "LORR_LNS2_DESTROY_MAX_ITERS":           "l2dmi",
    "LORR_EPIBTX_TFLOW_FOLLOW":                     "tff",
    "LORR_EPIBTX_TFLOW_REWARD_LAMBDA":             "tfrl",
    "LORR_EPIBTX_TFLOW_PENALTY_LAMBDA":            "tfpl",
    "LORR_EPIBTX_TFLOW_FREE_RADIUS":               "tffr",
    "LORR_EPIBTX_TFLOW_FOLLOW_PENALTY_CAP":        "tfpc",
    "LORR_EPIBTX_TFLOW_FOLLOW_LOOKAHEAD":          "tfla",
    "LORR_EPIBTX_TFLOW_FOLLOW_USE_DHM":            "tfdhm",
    "LORR_EPIBTX_TFLOW_FOLLOW_BG_MIN_PERIOD_MS":   "tfbg",
    "LORR_EPIBTX_TFLOW_PENALTY_CONNECTIVITY_SCALE": "tfcs",
    "LORR_EPIBTX_TFLOW_CONNECTIVITY_RADIUS":       "tfcr",
    "LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA": "tfcpl",
    "LORR_EPIBTX_TFLOW_TRACE":                     "tftr",
    "LORR_MSEPIBTX_TFLOW_PREFIX":                  "mtfp",
    "LORR_EPIBTX_TFLOW_PRESENCE":                  "tfp",
    "LORR_EPIBTX_TFLOW_PRESENCE_DECAY":            "tfpd",
    "LORR_EPIBTX_TFLOW_PRESENCE_RADIUS":           "tfpr",
    "LORR_EPIBTX_TFLOW_PRESENCE_FALLOFF":          "tfpf",
    "LORR_EPIBTX_TFLOW_PRESENCE_DEPOSIT":          "tfpdep",
    "LORR_EPIBTX_TFLOW_PRESENCE_WEIGHT":           "tfpw",
    "LORR_EPIBTX_TFLOW_PRESENCE_THREADS":          "tfpt",
    "LORR_EPIBTX_TFLOW_PRESENCE_REBUILD_CAP":      "tfprc",
    "LORR_TFLOW_DUMP":                             "tfd",
    "LORR_TFLOW_DUMP_EVERY":                       "tfde",
    "LORR_TFLOW_DUMP_FIELD":                       "tfdf",
    "LORR_TFLOW_DUMP_FIELD_EVERY":                 "tfdfe",
}


def _env_short_key(key: str) -> str:
    """Short alias для env-ключа в tag/CSV (LORR_EPIBT17_HM_AGG → 'agg')."""
    if key in _ENV_KEY_SHORT_NAMES:
        return _ENV_KEY_SHORT_NAMES[key]
    return key.lower().replace("lorr_", "")


def _env_short_val(value: str) -> str:
    """Path-safe значение env для tag/имени файла. Пути (LORR_LOAD_GG=a/b/c.txt)
    содержат слэши → ломают путь run_*.log. Берём basename без расширения и
    заменяем любой не-[A-Za-z0-9._-] символ на '-'. На env, передаваемый в
    бинарь, НЕ влияет (он берётся из отдельного dict)."""
    tail = value.rsplit("/", 1)[-1].rsplit("\\", 1)[-1]
    if tail.endswith(".txt"):
        tail = tail[: -len(".txt")]
    return "".join(ch if (ch.isalnum() or ch in "._-") else "-" for ch in tail)


def _env_extra_tag(env_extra: dict[str, str]) -> str:
    """Суффикс к tag'у ячейки для env_extra: '_agg=LAST_cap=1.0'.

    Формирует стабильный (детерминированный) суффикс для уникальности
    log/csv/json при свипе через --env-sweep. Пустой dict → пустая строка.
    """
    if not env_extra:
        return ""
    parts: list[str] = []
    for key in sorted(env_extra):
        parts.append(f"{_env_short_key(key)}={_env_short_val(env_extra[key])}")
    return "_" + "_".join(parts)


def planner_label(
    planner: str,
    epibt_depth: int,
    hm_lambda: float | None = None,
    hm_decay: float | None = None,
    env_extra: dict[str, str] | None = None,
) -> str:
    """Форматирует tag для CSV/log.

    EPIBT15(6,1.0,0.95) — если заданы lambda и decay (для EPIBT15-family).
    EPIBT(6) — для EPIBT-family без lambda/decay.
    PIBT — для остальных.
    Если задан env_extra (--env-sweep), добавляется суффикс [k=v,k=v]
    для уникальности в CSV.
    """
    if planner in EPIBT_FAMILY_PLANNERS:
        if (
            planner in EPIBT15_FAMILY_PLANNERS
            and hm_lambda is not None
            and hm_decay is not None
        ):
            base = (
                f"{planner}({epibt_depth},"
                f"{_format_hm_param(hm_lambda)},"
                f"{_format_hm_param(hm_decay)})"
            )
        else:
            base = f"{planner}({epibt_depth})"
    else:
        base = planner
    if env_extra:
        suffix = ",".join(
            f"{_env_short_key(k)}={_env_short_val(env_extra[k])}" for k in sorted(env_extra)
        )
        base = f"{base}[{suffix}]"
    return base


def single_thread_run_env() -> dict[str, str]:
    """Environment so each lifelong run uses one OpenMP / BLAS thread."""
    e = os.environ.copy()
    for k, v in (
        ("OMP_NUM_THREADS", "1"),
        ("OMP_THREAD_LIMIT", "1"),
        ("OPENBLAS_NUM_THREADS", "1"),
        ("MKL_NUM_THREADS", "1"),
        ("VECLIB_MAXIMUM_THREADS", "1"),
        ("NUMEXPR_NUM_THREADS", "1"),
    ):
        e[k] = v
    return e


def default_build_jobs(parallel_cells: int, threads: int) -> int:
    # Сборка теперь одна на весь прогон (не per-cell), так что нет смысла делить
    # cpu на parallel. Берём min(cpu, parallel * threads): верхняя граница —
    # физические ядра, нижняя — оценка реально нужного CPU-loaded за прогон
    # (в фазе 2 активно parallel одновременно запускаемых lifelong'ов по threads
    # потоков). Это покрывает и 96-ядерный сервер (parallel=32, threads=30 →
    # 96), и ноутбук (parallel=1, threads=8 → 8), не раздувая build-jobs без
    # нужды.
    cpu = os.cpu_count() or 8
    return max(1, min(cpu, parallel_cells * threads))


def _summarize_times(name: str, values: list[float]) -> str:
    if not values:
        return ""
    if len(values) == 1:
        return f"{name}={values[0]:.1f}s"
    return (
        f"{name}: sum={sum(values):.1f}s "
        f"median={statistics.median(values):.1f}s "
        f"min={min(values):.1f}s "
        f"max={max(values):.1f}s"
    )


def _empty_row(
    *,
    scenario_key: str,
    map_type: str,
    test_id: int,
    planner: str,
    scheduler: str,
    guidance: str,
    steps: int,
    epibt_depth: int,
    exit_code: str,
    note: str,
    executor: str = "",
    micro_planner: str = "DISABLE",
    hm_lambda: float | None = None,
    hm_decay: float | None = None,
    env_extra: dict[str, str] | None = None,
    action_cost: int | str = "",
    plan_budget_ms: int | str | None = None,
) -> dict:
    """Пустая строка CSV для build_failed / no_binary / прочих отказов до run'а."""
    row = {
        "task type": "MAPF_T",
        "scenario": scenario_key,
        "map type": map_type,
        "test id": str(test_id),
        "scheduler type": scheduler,
        "planner type": planner_label(planner, epibt_depth, hm_lambda, hm_decay, env_extra),
        "graph guidance type": guidance.lower(),
        "executor": executor,
        "micro planner": micro_planner.lower(),
        "agents num": "",
        "steps num": str(steps),
        "action cost": "" if action_cost == "" else str(action_cost),
        "plan budget (ms)": "" if plan_budget_ms is None else str(plan_budget_ms),
        "finished tasks": "",
        "throughput": "",
        "F": "",
        "R": "",
        "C": "",
        "w": "",
        "T": "",
        "total actions": "",
        "F dur": "",
        "R dur": "",
        "C dur": "",
        "w dur": "",
        "T dur": "",
        "total dur": "",
        "avg step time (ms)": "",
        "avg scheduler time (ms)": "",
        "avg planner time (ms)": "",
        "avg executor time (ms)": "",
        "schedule errors": "",
        "planner errors": "",
        "pos miss %": "",
        "node miss %": "",
        "predict mh avg": "",
        "exit code": exit_code,
        "wall time (s)": "",
        "note": note,
    }
    for k in MOTION_METRIC_FIELDS:
        row[k] = ""
    return row


def build_once(
    repo: Path,
    build_dir: Path,
    logs_dir: Path,
    build_jobs: int,
    extra_cmake: list[str] | None = None,
    incremental: bool = False,
) -> dict:
    """Фаза 1: configure + cmake --build для единственного разделяемого билда.

    LORR_PLANNER / LORR_SCHEDULER / LORR_GUIDANCE теперь рантайм-env,
    поэтому весь матричный прогон пользуется одним бинарником. Расширение
    build-каталога в bench_build/cell_<tag>/ отменено.

    По умолчанию (`incremental=False`) ВСЕГДА сносим build_dir перед сборкой.
    Это защита от ABI-mismatch инкрементальных сборок: если в `*.hpp` меняется
    layout struct'а (например, в `config::Config` добавилось поле), cmake
    может пропустить пересборку зависимых TU, и в одном бинарнике окажутся
    .o-файлы с разным sizeof/offset одного и того же типа — `get_config().threads`
    тогда читает мусор. Полный rebuild стоит ~1-2 мин на 32 ядрах, но
    избавляет от непостижимых регрессий типа «scheduler выдаёт fb=N
    вместо assigned=N» (см. историю rand-A/fulfill-A).

    `incremental=True` (флаг бенчмарка `--incremental-build`) — сохраняем
    build_dir между прогонами, cmake сам решает, что пересобрать. Быстрее,
    но риск ABI-mismatch на ваше усмотрение: применять, когда правились
    только .cpp в одной директории, без правок layout'а struct'ов в .hpp.

    Лог пишется в logs/build.log. Возвращает dict с полями:
      - ok: bool
      - exe: Path — путь к build/lifelong (существует при ok=True)
      - log_path: Path
      - build_failure: (rc, note) | None
      - configure_s / build_s: float (частичное значение при падении)
    """
    log_path = logs_dir / "build.log"
    if not incremental and build_dir.exists():
        shutil.rmtree(build_dir, ignore_errors=True)
    build_dir.mkdir(parents=True, exist_ok=True)
    exe = build_dir / "lifelong"

    configure_s = 0.0
    build_s = 0.0
    with open(log_path, "w", encoding="utf-8") as logf:
        try:
            debug_off = bool(extra_cmake) and any("LORR_LOG_LEVEL=0" in c for c in extra_cmake)
            if not debug_off:
                logf.write(
                    "# LORR_LOG_LEVEL=4 (DEBUG): C++ DEBUG_LOG planner/scheduler logs on stderr "
                    "(merged into simulation logs). Disable per-run with --no-debug.\n"
                )
            logf.write(f"# build dir: {build_dir}\n")
            t_cfg = time.perf_counter()
            configure_build(repo, build_dir, logf, extra_cmake)
            configure_s = time.perf_counter() - t_cfg
            logf.write(f"# configure took {configure_s:.2f}s\n")
            logf.write("# build\n")
            t_build = time.perf_counter()
            build(repo, build_dir, logf, build_jobs)
            build_s = time.perf_counter() - t_build
            logf.write(f"# build took {build_s:.2f}s\n")
        except subprocess.CalledProcessError as e:
            logf.write(f"\nBUILD FAILED exit={e.returncode}\n")
            return {
                "ok": False,
                "exe": exe,
                "log_path": log_path,
                "build_failure": (e.returncode, "build_failed"),
                "configure_s": configure_s,
                "build_s": build_s,
            }

    if not exe.is_file():
        with open(log_path, "a", encoding="utf-8") as af:
            af.write("\nNo lifelong binary after build\n")
        return {
            "ok": False,
            "exe": exe,
            "log_path": log_path,
            "build_failure": (-1, "no_binary"),
            "configure_s": configure_s,
            "build_s": build_s,
        }

    return {
        "ok": True,
        "exe": exe,
        "log_path": log_path,
        "build_failure": None,
        "configure_s": configure_s,
        "build_s": build_s,
    }


def simulate_cell(
    repo: Path,
    logs_dir: Path,
    exe: Path,
    inp: Path,
    scenario_key: str,
    map_type: str,
    test_id: int,
    planner: str,
    scheduler: str,
    guidance: str,
    executor: str,
    micro_planner: str,
    steps: int,
    epibt_depth: int,
    executor_env: dict[str, str] | None = None,
    hm_lambda: float | None = None,
    hm_decay: float | None = None,
    env_extra: dict[str, str] | None = None,
    combined_mode: bool = False,
    plan_budget_ms: int | None = None,
    print_config_only: bool = False,
    write_heatmaps: str = "none",
) -> dict:
    """Фаза 2: запуск shared-бинарника lifelong с env-выбором планировщика.

    ``plan_budget_ms`` (если задан) уезжает в lifelong как ``-t <ms>``
    (planCommTimeLimit). Используется тест-системными сценариями
    (TEST_SYSTEM_PARAMS), чтобы воспроизвести eval-budget локально. Без
    параметра lifelong применяет CLI-дефолт driver.cpp = 1000 ms.
    ``steps`` для тест-системных сценариев приходит из TEST_SYSTEM_PARAMS
    (sim_ticks); вызывающая сторона уже подставила нужное значение.

    ``print_config_only=True`` пробрасывает --printConfigAndExit: lifelong
    печатает блок [config] и выходит без preprocess/simulate (smoke-режим
    «убедиться, что бенчмарк правильно резолвит параметры запуска»).
    """
    depth_tag = f"_d{epibt_depth}" if planner in EPIBT_FAMILY_PLANNERS else ""
    hm_tag = ""
    if (
        planner in EPIBT15_FAMILY_PLANNERS
        and hm_lambda is not None
        and hm_decay is not None
    ):
        hm_tag = (
            f"_l{_format_hm_param(hm_lambda)}_dc{_format_hm_param(hm_decay)}"
        )
    env_extra = env_extra or {}
    env_extra_tag = _env_extra_tag(env_extra)
    # mp в tag добавляется только при ENABLE, чтобы существующие лог-имена
    # без micro-planner (DISABLE = дефолт) не менялись и diff'ы со
    # старыми прогонами оставались читаемыми.
    mp_tag = "_mp" if micro_planner == "ENABLE" else ""
    tag = f"{scenario_key}_{test_id:02d}_{planner}{depth_tag}{hm_tag}_{scheduler}_{guidance}_{executor}{mp_tag}{env_extra_tag}"
    # Длинный env-тег (много --env-sweep ключей) может превысить лимит имени файла
    # (ext4: 255 символов на компонент) → OSError "File name too long". Обрезаем
    # env-часть, добавляя короткий хеш полного тега для уникальности имён ячеек.
    if len(tag) > 200:
        import hashlib
        base = f"{scenario_key}_{test_id:02d}_{planner}{depth_tag}{hm_tag}_{scheduler}_{guidance}_{executor}{mp_tag}"
        digest = hashlib.sha1(env_extra_tag.encode()).hexdigest()[:8]
        keep = max(0, 200 - len(base) - 10)
        tag = f"{base}{env_extra_tag[:keep]}_{digest}"
    # Раскладываем артефакты по подпапкам внутри logs/, чтобы корневая папка
    # содержала только сводные CSV + build.log:
    #   logs/runs/run_<tag>.log         — stdout+stderr lifelong
    #   logs/out/out_<tag>.json         — out_*.json (входной для analyze_run)
    #   logs/heatmaps/heatmap_<tag>-*.png — PNG-хитмапы (при --heatmaps png)
    runs_dir = logs_dir / "runs"
    out_dir = logs_dir / "out"
    heatmaps_dir = logs_dir / "heatmaps"
    runs_dir.mkdir(parents=True, exist_ok=True)
    out_dir.mkdir(parents=True, exist_ok=True)
    if write_heatmaps == "png":
        heatmaps_dir.mkdir(parents=True, exist_ok=True)
    log_path = runs_dir / f"run_{tag}.log"
    out_json = out_dir / f"out_{tag}.json"

    # outputScreen (-c): при --heatmaps png planner-side dump (plannerPaths) и
    # verbose errors-лог не нужны — heatmap считается из actualPaths + лежит в
    # поле out.json["heatmap"], а на dense/per-tick (особенно MSEPIBTX TICK)
    # plannerPaths+errors раздувают out.json до гигабайт и делают rsync-pull
    # неподъёмным. saveResults: screen<=2 пишет actualPaths, screen<=1 добавляет
    # plannerPaths+errors. Поэтому heatmap-прогоны → -c 2 (лёгкий, pull'абельный),
    # обычные → -c 1 (полный дамп).
    output_screen = "2" if write_heatmaps == "png" else "1"
    cmd = [
        str(exe),
        "--inputFile",
        str(inp),
        "-o",
        str(out_json),
        "-c",
        output_screen,
        "-s",
        str(steps),
        "-d",
        "3",
        # preprocessTimeLimit: CLI-дефолт driver.cpp = 30 000 ms, а тест-система
        # даёт 1 800 000 ms (30 min) — см. Prepare_Your_Submission.md. На больших
        # картах (Boston_0_256 Precomputed ~34 GiB) 30 s локально не хватает;
        # явно поднимаем до 30 мин, чтобы воспроизвести evaluation-бюджет.
        "-p",
        "1800000",
    ]
    if plan_budget_ms is not None:
        # planCommTimeLimit (-t): per-scenario бюджет планировщика. Без него
        # lifelong использует CLI-дефолт 1000 ms (driver.cpp:53). Тест-системные
        # сценарии задают свой бюджет в TEST_SYSTEM_PARAMS.
        cmd += ["-t", str(int(plan_budget_ms))]
    # Combined-трек: отключаем валидацию «staged_actions = prefix(prev + plan)»
    # (validate_staged_actions_prefix в src/Simulator.cpp), чтобы executor
    # micro-planner мог произвольно перезаписывать staged_actions per-tick.
    # См. driver.cpp:49 и Prepare_Your_Submission.md §combined-track.
    if combined_mode:
        cmd.append("--disableStagedActionValidation")
    if print_config_only:
        cmd.append("--printConfigAndExit")
    run_env = single_thread_run_env()
    # Runtime выбор планировщика / scheduler / guidance / executor. Читается в
    # solution/src/bridge/shared_env_bridge.cpp (resolve_*_type_once). Невалидная
    # строка → мост возвращается к дефолту из solution/src/settings.hpp и пишет
    # warning в stderr.
    # Sentinel CONFIG_DEFAULT → не выставлять соответствующий LORR_* env var,
    # бинарник возьмёт значение из kDefaults (solution/src/utils/config.hpp).
    if planner != CONFIG_DEFAULT:
        run_env["LORR_PLANNER"] = planner
    if scheduler != CONFIG_DEFAULT:
        run_env["LORR_SCHEDULER"] = scheduler
    if guidance != CONFIG_DEFAULT:
        run_env["LORR_GUIDANCE"] = guidance
    if executor != CONFIG_DEFAULT:
        run_env["LORR_EXECUTOR"] = executor
    if micro_planner != CONFIG_DEFAULT:
        run_env["LORR_MICRO_PLANNER"] = micro_planner
    if planner in EPIBT_FAMILY_PLANNERS:
        run_env["LORR_EPIBT_DEPTH"] = str(epibt_depth)
    hm_env: dict[str, str] = {}
    if planner in EPIBT15_FAMILY_PLANNERS:
        if hm_lambda is not None:
            hm_env["LORR_EPIBT15_HM_LAMBDA"] = _format_hm_param(hm_lambda)
        if hm_decay is not None:
            hm_env["LORR_EPIBT15_HM_DECAY"] = _format_hm_param(hm_decay)
    for key, value in hm_env.items():
        run_env[key] = value
    executor_env = executor_env or {}
    # Per-cell substitution для значений --executor-env: позволяет передавать
    # LORR_EXECUTOR_TRACE=/tmp/trace_{scenario}_{executor}.ndjson без коллизий
    # между ячейками (важно при parallel>1 или последовательном прогоне нескольких
    # scenario × executor — без подстановки все cells пишут в один файл).
    _fmt_ctx = {
        "scenario": scenario_key,
        "executor": executor,
        "planner": planner,
        "scheduler": scheduler,
        "guidance": guidance,
        "tag": tag,
    }
    def _maybe_format(v: str) -> str:
        if "{" not in v:
            return v
        try:
            return v.format(**_fmt_ctx)
        except (KeyError, IndexError, ValueError):
            return v
    executor_env = {k: _maybe_format(v) for k, v in executor_env.items()}
    for key, value in executor_env.items():
        run_env[key] = value
    for key, value in env_extra.items():
        run_env[key] = value
    # Predict-quality probe (executor's predicted_states vs реальный system_states).
    # Включаем по умолчанию — overhead копеечный (один проход по агентам в
    # process_new_plan).  По завершении lifelong наш atexit-flush
    # (solution/src/executor/predict_quality_sink.cpp) дописывает в out.json
    # массивы predictCompared / predictPosMiss / predictNodeMiss / predictOriMiss
    # / predictManhattanAvg по round'ам — по аналогии с plannerTimes/etc.
    # Чтобы он знал куда писать, передаём путь через env. Пользователь может
    # отключить probe через --executor-env LORR_PREDICT_QUALITY=0.
    run_env.setdefault("LORR_PREDICT_QUALITY", "1")
    # Включаем по дефолту plan_stats (per-step build-метрики + per-cell
    # action distribution). Логи летят в stderr → попадают в logs/runs/*.log.
    # Cost ~0.5% wall time на больших картах. Отключить: LORR_STRAPLE_PLAN_STATS=0.
    run_env.setdefault("LORR_STRAPLE_PLAN_STATS", "1")
    # Heatmap: при --heatmaps png просим C++ (src/heatmap.cpp, хук в driver.cpp)
    # посчитать per-cell traffic-grids и положить их в out.json["heatmap"].
    # Рендер PNG делаем ниже из этого поля (не пересчитываем в python).
    if write_heatmaps == "png":
        run_env["LORR_HEATMAP"] = "1"
    run_env["LORR_OUT_JSON"] = str(out_json)
    hm_env_prefix = "".join(f"{k}={v} " for k, v in hm_env.items())
    executor_env_prefix = "".join(f"{k}={v} " for k, v in executor_env.items())
    env_extra_prefix = "".join(f"{k}={v} " for k, v in env_extra.items())
    t0 = time.perf_counter()
    try:
        with open(log_path, "w", encoding="utf-8") as af:
            af.write(f"# scenario: {scenario_key}\n")
            af.write(
                f"# planner={planner} scheduler={scheduler} "
                f"guidance={guidance} executor={executor} "
                f"micro_planner={micro_planner} "
                f"combined_mode={combined_mode}\n"
            )
            if executor_env:
                af.write("# executor_env: " + ", ".join(
                    f"{k}={v}" for k, v in executor_env.items()
                ) + "\n")
            if env_extra:
                af.write("# env_extra: " + ", ".join(
                    f"{k}={v}" for k, v in env_extra.items()
                ) + "\n")
            af.write(f"# input: {inp}\n")
            af.write("# run simulation (OMP_NUM_THREADS=1)\n")
            depth_prefix = (
                f"LORR_EPIBT_DEPTH={epibt_depth} "
                if planner in EPIBT_FAMILY_PLANNERS
                else ""
            )
            af.write(
                f"$ LORR_PLANNER={planner} LORR_SCHEDULER={scheduler} "
                f"LORR_GUIDANCE={guidance} LORR_EXECUTOR={executor} "
                f"LORR_MICRO_PLANNER={micro_planner} "
                + depth_prefix
                + hm_env_prefix
                + executor_env_prefix
                + env_extra_prefix
                + " ".join(cmd) + "\n"
            )
            af.flush()
            # Нормальный sim-прогон: stdout уводим в DEVNULL. Unmodifiable harness
            # src/ActionModel.cpp печатает cout'ом "[ActionModel] ..." и "reason for
            # waiting" на КАЖДОГО ждущего агента каждый тик — на ошибко-ёмких ячейках
            # (напр. все агенты W) это мегабайты/ячейку, раздувало logs/runs до десятков
            # GB → disk-full. Метрики берутся из out.json, не из stdout. Наши диагностики
            # (LOG-макрос, crash-backtrace) идут в stderr → сохраняем их в run-log.
            # print_config_only печатает конфиг в stdout → для него stdout оставляем.
            p = subprocess.run(
                cmd,
                cwd=str(repo),
                stdout=(af if print_config_only else subprocess.DEVNULL),
                stderr=af,
                text=True,
                env=run_env,
            )
        wall = time.perf_counter() - t0
        rc = p.returncode
    except Exception as ex:
        wall = time.perf_counter() - t0
        rc = -1
        with open(log_path, "a", encoding="utf-8") as af:
            af.write(f"\nRUN EXCEPTION: {ex}\n")

    task_type = "MAPF_T"
    agents = ""
    finished = ""
    thr = ""
    f = r = c = w = t_na = tot = ""
    fd = rd = cd = wd = td = totd = ""
    avg_step = ""
    avg_plan = ""
    avg_sched = ""
    avg_exec = ""
    schedule_errors = ""
    planner_errors = ""
    action_cost_str = ""

    # Post-sim analysis: парсим out_json ОДИН РАЗ, переиспользуем `data` и
    # `free` (map mask) во всех downstream-функциях. Раньше json.loads и
    # load_map повторно вызывались в analyze_run + write_wait_heatmap +
    # write_traffic_heatmaps — на fulfill-A (58 MB JSON, 5000 агентов)
    # это давало ~1-2 минуты лишнего парсинга на cell. Теперь один проход.
    data: dict | None = None
    free: list[list[bool]] | None = None
    if out_json.is_file() and rc == 0:
        try:
            data = json.loads(out_json.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, ValueError, TypeError) as ex:
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(f"\nparse json failed: {ex}\n")
            data = None
        # Merge sidecar predict-NDJSON в out.json как 5 массивов (по аналогии
        # с plannerTimes/etc). Sidecar пишет solution/src/executor/
        # predict_quality_sink.cpp по одной NDJSON-строке на planning round.
        # Атомарность: если merge падает, оставляем sidecar для отладки;
        # успешный merge — sidecar удаляется.
        predict_sidecar = out_json.with_suffix(out_json.suffix + ".predict.ndjson")
        if data is not None and predict_sidecar.is_file():
            try:
                pred_t: list[int] = []
                pred_n: list[int] = []
                pred_cmp: list[int] = []
                pred_pos: list[int] = []
                pred_ori: list[int] = []
                pred_node: list[int] = []
                pred_mh_avg: list[float] = []
                pred_mh_max: list[int] = []
                pred_worst: list[int] = []
                with open(predict_sidecar, "r", encoding="utf-8") as sf:
                    for raw in sf:
                        raw = raw.strip()
                        if not raw:
                            continue
                        try:
                            ev = json.loads(raw)
                        except json.JSONDecodeError:
                            continue
                        pred_t.append(int(ev["t"]))
                        pred_n.append(int(ev["N"]))
                        pred_cmp.append(int(ev["cmp"]))
                        pred_pos.append(int(ev["pos"]))
                        pred_ori.append(int(ev["ori"]))
                        pred_node.append(int(ev["node"]))
                        pred_mh_avg.append(float(ev["mh_avg"]))
                        pred_mh_max.append(int(ev["mh_max"]))
                        pred_worst.append(int(ev["worst"]))
                data["predictSystemTimestep"] = pred_t
                data["predictAgentsTotal"] = pred_n
                data["predictCompared"] = pred_cmp
                data["predictPosMiss"] = pred_pos
                data["predictOriMiss"] = pred_ori
                data["predictNodeMiss"] = pred_node
                data["predictManhattanAvg"] = pred_mh_avg
                data["predictManhattanMax"] = pred_mh_max
                data["predictWorstAgent"] = pred_worst
                # Зеркало predict-кривых в metrics.predict.series, чтобы вьюер движения
                # scripts/viewer.html (collectMetricSeries) рисовал точность предсказания
                # планера СИНХРОННО с solve_ms/stuck/throughput по тикам. Отдельная группа:
                # своя ось tick=predictSystemTimestep (каденция ≠ planner/executor series).
                # Только при наличии metrics-блока (LORR_STATS-сборка) — в submission/--no-stats
                # его нет, группа не появляется (гейт consistent с остальными series).
                if pred_t and isinstance(data.get("metrics"), dict):
                    data["metrics"]["predict"] = {
                        "series": {
                            "tick": pred_t,
                            "pos_miss": pred_pos,
                            "node_miss": pred_node,
                            "ori_miss": pred_ori,
                            "manhattan_avg": pred_mh_avg,
                            "worst_agent": pred_worst,
                        }
                    }
                with open(out_json, "w", encoding="utf-8") as oj:
                    json.dump(data, oj)
                try:
                    predict_sidecar.unlink()
                except OSError:
                    pass
            except (OSError, KeyError, ValueError, TypeError) as ex:
                with open(log_path, "a", encoding="utf-8") as af:
                    af.write(f"\nmerge predict sidecar failed: {ex}\n")
        if data is not None and _load_map is not None:
            try:
                _, _, free_loaded = _load_map(inp)
                free = free_loaded
            except (OSError, ValueError, KeyError) as ex:
                with open(log_path, "a", encoding="utf-8") as af:
                    af.write(f"\nload_map failed: {ex}\n")
                free = None

    if data is not None:
        try:
            task_type = data.get("actionModel", "MAPF_T")
            agents = str(data.get("teamSize", ""))
            finished = str(data.get("numTaskFinished", ""))
            schedule_errors = str(data.get("numScheduleErrors", ""))
            planner_errors = str(data.get("numPlannerErrors", ""))
            ac_val = data.get("agentMaxCounter")
            if ac_val is not None:
                action_cost_str = str(ac_val)
            msteps = int(data.get("makespan", steps))
            if msteps > 0 and finished.isdigit():
                thr = f"{int(finished) / msteps:.6f}"
            (
                fc,
                rr,
                cc,
                wc,
                tc,
                fdi,
                rdi,
                cdi,
                wdi,
                tdi,
            ) = count_segments_and_durations(data.get("actualPaths"))
            f, r, c, w = str(fc), str(rr), str(cc), str(wc)
            t_na = str(tc)
            tot = str(fc + rr + cc + wc + tc)
            fd, rd, cd, wd, td = (
                str(fdi),
                str(rdi),
                str(cdi),
                str(wdi),
                str(tdi),
            )
            totd = str(fdi + rdi + cdi + wdi + tdi)
            avg_step = f"{1000.0 * wall / max(msteps, 1):.6f}"
            avg_plan = _avg_ms_from_json_field(data, "plannerTimes")
            avg_sched = _avg_ms_from_json_field(data, "schedulerTimes")
            avg_exec = _avg_ms_from_json_field(data, "executorTimes")
        except (ValueError, TypeError) as ex:
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(f"\nparse json fields failed: {ex}\n")

    # Predict-quality метрики из out.json. C++ executor (см.
    # solution/src/executor/predict_quality_sink.cpp) накапливает per-round
    # массивы и через atexit дописывает их в out.json (путь берёт из env
    # LORR_OUT_JSON, который мы выставляем при запуске):
    #   "predictCompared":[N,N,...]    — сколько агентов сравнили в round'е
    #   "predictPosMiss":[k,k,...]     — у скольких location != actual
    #   "predictNodeMiss":[k,k,...]    — у скольких (loc,ori) != (actual_loc,actual_ori)
    # Усредняем по всем round'ам с cmp>0 (microavg в %).
    pos_pct_str = ""
    node_pct_str = ""
    mh_avg_str = ""
    if data is not None:
        try:
            cmp_arr = data.get("predictCompared") or []
            pos_arr = data.get("predictPosMiss") or []
            node_arr = data.get("predictNodeMiss") or []
            mh_arr = data.get("predictManhattanAvg") or []
            cmp_total = 0
            pos_total = 0
            node_total = 0
            mh_weighted_total = 0.0
            for i in range(min(len(cmp_arr), len(pos_arr), len(node_arr))):
                cmp_n = int(cmp_arr[i])
                if cmp_n <= 0:
                    continue
                cmp_total += cmp_n
                pos_total += int(pos_arr[i])
                node_total += int(node_arr[i])
                if i < len(mh_arr):
                    mh_weighted_total += float(mh_arr[i]) * cmp_n
            if cmp_total > 0:
                pos_pct_str = _fmt_metric(100.0 * pos_total / cmp_total)
                node_pct_str = _fmt_metric(100.0 * node_total / cmp_total)
                mh_avg_str = _fmt_metric(mh_weighted_total / cmp_total)
        except (TypeError, ValueError) as ex:
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(f"\nparse predict* arrays failed: {ex}\n")

    motion_row: dict[str, str] = {k: "" for k in MOTION_METRIC_FIELDS}
    # Приоритет 1: motion-метрики, посчитанные в C++ и дописанные в out.json
    # (src/motion_metrics.cpp, вызов из driver.cpp). Тогда python ничего не
    # считает — просто переносит их в таблицу (быстро на fulfill/iron).
    # out.json["metrics"] — иерархия по компонентам: {motion:{...}, planner:{...},
    # ...}. Разворачиваем в плоские колонки CSV: motion.* → <key>, остальные
    # категории → <category>_<key> (planner.wait_share → planner_wait_share).
    cpp_metrics: dict | None = None
    config_row: dict[str, str] = {}
    try:
        with open(out_json, "r", encoding="utf-8") as jf:
            _oj = json.load(jf)
        mtree = _oj.get("metrics") if isinstance(_oj, dict) else None
        if isinstance(mtree, dict):
            cpp_metrics = {}

            # Рекурсивный разворот: motion.* → <key>; остальное → <cat>.<sub>.…
            # (имя колонки = dot-путь: planner.epibtx.recursion_avg).
            # Только скаляры; вложенные массивы (planner.series.* — per-tick для
            # metrics_viewer.html) в таблицу не идут.
            def _walk(node: dict, prefix: str) -> None:
                for k, v in node.items():
                    name = k if prefix == "" else f"{prefix}.{k}"
                    if isinstance(v, dict):
                        _walk(v, name)
                    elif isinstance(v, (int, float)) and not isinstance(v, bool):
                        cpp_metrics[name] = v

            for category, sub in mtree.items():
                if isinstance(sub, dict):
                    _walk(sub, category)  # motion.* тоже с префиксом

        # Полная параметризация прогона из out.json["config"] (пишет C++
        # motion_metrics.cpp::build_config_json — фактические значения после
        # env-override). Разворачиваем в колонки config.* ДИНАМИЧЕСКИ: новое
        # поле в config.hpp+сериализаторе появляется в CSV без правок здесь
        # (_write_csv дописывает неизвестные ключи в хвост fieldnames).
        ctree = _oj.get("config") if isinstance(_oj, dict) else None
        if isinstance(ctree, dict):

            def _walk_cfg(node: dict, prefix: str) -> None:
                for k, v in node.items():
                    name = f"{prefix}.{k}"
                    if isinstance(v, dict):
                        _walk_cfg(v, name)
                    elif isinstance(v, bool):
                        config_row[name] = "1" if v else "0"
                    elif isinstance(v, (int, float)):
                        config_row[name] = _fmt_metric(v)
                    else:
                        config_row[name] = str(v)

            _walk_cfg(ctree, "config")
    except (OSError, ValueError, json.JSONDecodeError):
        cpp_metrics = None

    if cpp_metrics is not None:
        for k in MOTION_METRIC_FIELDS:
            v = cpp_metrics.get(k)
            if v is not None:  # nlohmann сериализует NaN как null → пропускаем
                motion_row[k] = _fmt_metric(v)
    # Приоритет 2 (fallback): python-analyze, если C++-метрик нет и не запрещён.
    elif data is not None and _analyze_run is not None and not os.environ.get("LORR_BENCH_NO_ANALYZE"):
        try:
            m = _analyze_run(out_json, inp, data=data, free=free)
            # analyze_run возвращает плоские имена (dead_tick_fraction) — снимаем
            # "motion." префикс колонки при поиске в нём.
            for k in MOTION_METRIC_FIELDS:
                mk = k[len("motion."):] if k.startswith("motion.") else k
                if mk in m:
                    motion_row[k] = _fmt_metric(m[mk])
        except (ValueError, KeyError, TypeError, IndexError, OSError) as ex:
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(f"\nanalyze_run failed: {ex}\n")

    # Plan stats — читаем sidecar JSON (написан solution/src/planner/epibt/
    # plan_stats.cpp::write_summary_json_if_enabled). Стабильный источник
    # данных, не парсинг stderr-логов.
    plan_stats_row: dict[str, str] = {k: "" for k in PLAN_STATS_FIELDS}
    plan_stats_path = Path(str(out_json) + ".plan_stats.json")
    # ps_* убраны из CSV (PLAN_STATS_FIELDS пуст) — MSEPIBTX-only, на EPIBTX пусты.
    # Не читаем sidecar, чтобы не добавить orphan-ключи в row (DictWriter raise).
    if PLAN_STATS_FIELDS and plan_stats_path.exists():
        try:
            with open(plan_stats_path, "r", encoding="utf-8") as pf:
                ps = json.load(pf)
            plan_stats_row["ps_calls"] = str(ps.get("calls", ""))
            plan_stats_row["ps_build_accept_rate"] = _fmt_metric(ps.get("build_accept_rate", ""))
            plan_stats_row["ps_stuck_avg"] = _fmt_metric(ps.get("stuck_agents_avg", ""))
            plan_stats_row["ps_stuck_max"] = str(ps.get("stuck_agents_max", ""))
            plan_stats_row["ps_tail_conflict"] = str(ps.get("tail_conflict_skip", ""))
            plan_stats_row["ps_lns_iters"] = str(ps.get("lns_iters", ""))
            plan_stats_row["ps_lns_accept_rate"] = _fmt_metric(ps.get("lns_accept_rate", ""))
            bucket_keys = ["0_5", "5_25", "25_50", "50_75", "75_100"]
            for prefix, key in (("W", "W_avg"), ("R", "R_avg"), ("F", "F_avg")):
                arr = ps.get(key, [])
                if isinstance(arr, list):
                    for i, v in enumerate(arr[:5]):
                        plan_stats_row[f"ps_{prefix}_{bucket_keys[i]}"] = _fmt_metric(v)
        except (OSError, ValueError, json.JSONDecodeError) as ex:
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(f"\nparse plan_stats sidecar failed: {ex}\n")

    # heatmap_<tag>-{wait,visit,forward,rotate}.png: traffic-хитмапы напрямую
    # в PNG через analyze_run.write_traffic_heatmap_pngs (percentile-палитра:
    # ≤P5 green → ≤P20 yellow → ≤P50 orange → ≤P80 red → ≤P100 purple, walls
    # чёрные). Промежуточный .txt НЕ пишется — рендерим прямо из counts.
    # Используется бок-о-бок с editor.html GG для сравнения "горячо vs штраф
    # в GG" (см. solution/readme/guidance/iteration_loop.md).
    #
    # write_heatmaps='png' (default 'none') — флаг benchmark.py --heatmaps,
    # чтобы не платить ~10-30 сек matplotlib-рендеринга на тяжёлых картах,
    # когда хитмапы в данном прогоне не нужны.
    if write_heatmaps == "png" and data is not None:
        heatmap_base = heatmaps_dir / f"heatmap_{tag}"
        hm_field = data.get("heatmap") if isinstance(data, dict) else None
        if isinstance(hm_field, dict) and hm_field.get("rows"):
            # Предпочтительный путь: рендер прямо из out.json["heatmap"] (его
            # пишет src/heatmap.cpp). Траектории в python НЕ пересчитываются.
            try:
                result = render_heatmap_pngs_from_field(hm_field, heatmap_base)
                if not result or not any(result.values()):
                    with open(log_path, "a", encoding="utf-8") as af:
                        af.write(
                            "\n[heatmaps] render из out.json[heatmap] не записал ни "
                            "одного PNG (matplotlib/numpy недоступны?).\n"
                        )
            except (ValueError, KeyError, TypeError, IndexError, OSError) as ex:
                with open(log_path, "a", encoding="utf-8") as af:
                    af.write(f"\nrender_heatmap_pngs_from_field failed: {ex}\n")
        elif _write_traffic_heatmap_pngs is not None:
            # Fallback: поля heatmap нет (старый бинарь / LORR_HEATMAP не дошёл) —
            # считаем хитмапы в python из actualPaths (прежний путь).
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(
                    "\n[heatmaps] out.json[heatmap] отсутствует — fallback на "
                    "python-расчёт (analyze_run.write_traffic_heatmap_pngs).\n"
                )
            try:
                result = _write_traffic_heatmap_pngs(
                    out_json, inp, heatmap_base, data=data, free=free,
                )
                if not any(result.values()):
                    with open(log_path, "a", encoding="utf-8") as af:
                        af.write(
                            "\n[heatmaps] write_traffic_heatmap_pngs не записал ни "
                            "одного PNG.\n"
                        )
            except (ValueError, KeyError, TypeError, IndexError, OSError) as ex:
                with open(log_path, "a", encoding="utf-8") as af:
                    af.write(f"\nwrite_traffic_heatmap_pngs failed: {ex}\n")
        else:
            with open(log_path, "a", encoding="utf-8") as af:
                af.write(
                    "\n[heatmaps] SKIP: нет out.json[heatmap] и недоступен "
                    "analyze_run.write_traffic_heatmap_pngs (matplotlib/numpy?).\n"
                )

        # При --heatmaps png пространственная траектория уже захвачена полем
        # out.json["heatmap"] (+ PNG), поэтому объёмные сырые дампы actualPaths /
        # plannerPaths / errors из out.json убираем: на rand/maze они десятки MB,
        # а на патологических per-tick прогонах (напр. MSEPIBTX TICK) раздуваются
        # до гигабайт → rsync-pull становится неподъёмным (часы). Метрики,
        # throughput, schedules, tasks/events и heatmap остаются. Пишем
        # stripped-копию (не мутируем data — ниже из него собирается row).
        if isinstance(data, dict) and isinstance(data.get("heatmap"), dict):
            try:
                _heavy = ("actualPaths", "plannerPaths", "errors")
                slim = {k: v for k, v in data.items() if k not in _heavy}
                out_json.write_text(json.dumps(slim), encoding="utf-8")
            except (OSError, TypeError, ValueError) as ex:
                with open(log_path, "a", encoding="utf-8") as af:
                    af.write(f"\nslim out.json failed: {ex}\n")

    row = {
        "task type": task_type,
        "scenario": scenario_key,
        "map type": map_type,
        "test id": str(test_id),
        "scheduler type": scheduler,
        "planner type": planner_label(planner, epibt_depth, hm_lambda, hm_decay, env_extra),
        "graph guidance type": guidance.lower(),
        "executor": executor,
        "micro planner": micro_planner.lower(),
        "agents num": agents,
        "steps num": str(steps),
        "action cost": action_cost_str,
        "plan budget (ms)": "" if plan_budget_ms is None else str(int(plan_budget_ms)),
        "finished tasks": finished,
        "throughput": thr,
        "F": f,
        "R": r,
        "C": c,
        "w": w,
        "T": t_na,
        "total actions": tot,
        "F dur": fd,
        "R dur": rd,
        "C dur": cd,
        "w dur": wd,
        "T dur": td,
        "total dur": totd,
        "avg step time (ms)": avg_step,
        "avg scheduler time (ms)": avg_sched,
        "avg planner time (ms)": avg_plan,
        "avg executor time (ms)": avg_exec,
        "schedule errors": schedule_errors,
        "planner errors": planner_errors,
        "pos miss %": pos_pct_str,
        "node miss %": node_pct_str,
        "predict mh avg": mh_avg_str,
        "exit code": str(rc),
        "wall time (s)": f"{wall:.3f}",
        "note": "",
    }
    row.update(motion_row)
    row.update(plan_stats_row)
    row.update(config_row)
    return row


def run_benchmark_matrix(
    repo: Path,
    build_dir: Path,
    logs_dir: Path,
    work: list[tuple[
        str, Path, str, int, str, int, str, str, str, str, str,
        float | None, float | None, dict[str, str],
    ]],
    parallel: int,
    build_jobs: int,
    extra_cmake: list[str],
    steps: int,
    executor_env: dict[str, str] | None = None,
    combined_mode: bool = False,
    scenario_overrides: dict[str, dict[str, int]] | None = None,
    print_config_only: bool = False,
    write_heatmaps: str = "none",
    incremental_build: bool = False,
) -> tuple[list[dict], int, int]:
    """Двухфазный runner: одна сборка, потом параллельные симуляции с env-выбором.

    work: (scenario_key, inp_path, map_type, test_id, planner, epibt_depth,
            scheduler, guidance, executor, micro_planner,
            hm_lambda, hm_decay, env_extra).
    hm_lambda/hm_decay — None, если не заданы пользователем (бинарь возьмёт C++
    дефолты), либо float, если переданы через NAME(depth,lambda,decay).
    env_extra — dict env-vars, заполняемый --env-sweep (может быть пустым).
    Планировщик / scheduler / guidance теперь задаются в рантайме через env vars
    в simulate_cell, так что фаза 1 — ровно одна сборка на всю матрицу.

    scenario_overrides: dict[scenario_key -> {"sim_ticks": int,
    "plan_budget_ms": int}]. Используется тест-системными сценариями
    (TEST_SYSTEM_PARAMS): подменяет --steps и пробрасывает -t plan_budget_ms
    в lifelong. Для не-тест-системных сценариев пустой/None — используется
    глобальный --steps и CLI-дефолт planCommTimeLimit.

    Возвращает (rows, ok_count, fail_count). При падении сборки все ячейки идут
    в CSV как build_failed (симуляции не запускаются).
    """
    scenario_overrides = scenario_overrides or {}

    def _cell_steps(sk: str) -> int:
        return scenario_overrides.get(sk, {}).get("sim_ticks", steps)

    def _cell_plan_budget(sk: str) -> int | None:
        return scenario_overrides.get(sk, {}).get("plan_budget_ms")

    # action cost (`agentCounter`) лежит в JSON-конфиге сценария, в
    # scenario_overrides его нет. Парсим один раз на ключ.
    _action_cost_cache: dict[str, str] = {}

    def _cell_action_cost(sk: str) -> str:
        if sk in _action_cost_cache:
            return _action_cost_cache[sk]
        result = ""
        scen = SCENARIOS.get(sk)
        if scen is not None:
            try:
                cfg_data = json.loads(
                    (repo / scen[0]).read_text(encoding="utf-8")
                )
                ac_val = cfg_data.get("agentCounter")
                if ac_val is not None:
                    result = str(ac_val)
            except (json.JSONDecodeError, OSError, ValueError):
                pass
        _action_cost_cache[sk] = result
        return result

    # Фаза 1: ровно одна сборка (LORR_PLANNER/SCHEDULER/GUIDANCE теперь runtime).
    t_phase1 = time.perf_counter()
    heartbeat_set(phase="build", message=f"jobs={build_jobs}")
    mode_label = "incremental" if incremental_build else "full"
    print(
        f"[phase 1/2] building lifelong (jobs={build_jobs}, mode={mode_label})",
        flush=True,
    )
    build_result = build_once(
        repo,
        build_dir,
        logs_dir,
        build_jobs,
        extra_cmake,
        incremental=incremental_build,
    )
    phase1_elapsed = time.perf_counter() - t_phase1
    if build_result["ok"]:
        cfg_s = build_result["configure_s"]
        bld_s = build_result["build_s"]
        print(
            f"[phase 1/2] done in {phase1_elapsed:.1f}s "
            f"(configure={cfg_s:.1f}s, build={bld_s:.1f}s, log: {build_result['log_path']})",
            flush=True,
        )
    else:
        rc, note = build_result["build_failure"]
        print(
            f"[phase 1/2] BUILD FAILED rc={rc} note={note} in {phase1_elapsed:.1f}s "
            f"(log: {build_result['log_path']})",
            flush=True,
        )

    rows: list[dict] = []
    if not build_result["ok"]:
        rc, note = build_result["build_failure"]
        for (scenario_key, _inp, map_type, tid, planner, cell_depth,
                scheduler, guidance, executor, micro_planner,
                hm_lambda, hm_decay, env_extra) in work:
            cell_steps = scenario_overrides.get(scenario_key, {}).get("sim_ticks", steps)
            rows.append(
                _empty_row(
                    scenario_key=scenario_key,
                    map_type=map_type,
                    test_id=tid,
                    planner=planner,
                    scheduler=scheduler,
                    guidance=guidance,
                    executor=executor,
                    micro_planner=micro_planner,
                    steps=cell_steps,
                    epibt_depth=cell_depth,
                    exit_code=str(rc),
                    note=note,
                    hm_lambda=hm_lambda,
                    hm_decay=hm_decay,
                    env_extra=env_extra,
                    action_cost=_cell_action_cost(scenario_key),
                    plan_budget_ms=_cell_plan_budget(scenario_key),
                )
            )
        rows.sort(
            key=lambda r: (
                r["scenario"],
                int(r["test id"]),
                r["planner type"],
                r["scheduler type"],
                r["graph guidance type"],
                r.get("executor", ""),
                r.get("micro planner", ""),
            )
        )
        return rows, 0, len(work)

    exe: Path = build_result["exe"]

    # Фаза 2: параллельные симуляции с env-выбором планировщика.
    total_sim = len(work)
    t_phase2 = time.perf_counter()
    heartbeat_set(phase="sim", message=f"0/{total_sim} parallel={parallel}")
    print(
        f"[phase 2/2] simulating {total_sim} cell(s) with parallel={parallel}",
        flush=True,
    )
    executor_env = executor_env or {}

    with ProcessPoolExecutor(max_workers=parallel) as pool:
        sim_futures = {
            pool.submit(
                simulate_cell,
                repo,
                logs_dir,
                exe,
                inp_path,
                scenario_key,
                map_type,
                tid,
                planner,
                scheduler,
                guidance,
                executor,
                micro_planner,
                _cell_steps(scenario_key),
                cell_depth,
                executor_env,
                hm_lambda,
                hm_decay,
                env_extra,
                combined_mode,
                _cell_plan_budget(scenario_key),
                print_config_only,
                write_heatmaps,
            ): (scenario_key, tid, planner, cell_depth, scheduler, guidance,
                    executor, micro_planner, map_type,
                    hm_lambda, hm_decay, env_extra)
            for (scenario_key, inp_path, map_type, tid, planner, cell_depth,
                    scheduler, guidance, executor, micro_planner,
                    hm_lambda, hm_decay, env_extra) in work
        }
        sim_done = 0
        sim_wall_times: list[float] = []
        for fut in as_completed(sim_futures):
            (scenario_key, tid, planner, cell_depth, scheduler, guidance,
                    executor, micro_planner, map_type,
                    hm_lambda, hm_decay, env_extra) = sim_futures[fut]
            try:
                row = fut.result()
                rows.append(row)
            except Exception as ex:
                print(
                    f"[sim] {scenario_key} tid={tid} "
                    f"{planner}/{scheduler}/{guidance}/{executor}/mp={micro_planner} "
                    f"crashed: {ex}",
                    file=sys.stderr,
                    flush=True,
                )
                row = _empty_row(
                    scenario_key=scenario_key,
                    map_type=map_type,
                    test_id=tid,
                    planner=planner,
                    scheduler=scheduler,
                    guidance=guidance,
                    executor=executor,
                    micro_planner=micro_planner,
                    steps=_cell_steps(scenario_key),
                    epibt_depth=cell_depth,
                    exit_code="-1",
                    note="sim_crashed",
                    hm_lambda=hm_lambda,
                    hm_decay=hm_decay,
                    env_extra=env_extra,
                    action_cost=_cell_action_cost(scenario_key),
                    plan_budget_ms=_cell_plan_budget(scenario_key),
                )
                rows.append(row)
            sim_done += 1
            heartbeat_set(message=f"{sim_done}/{total_sim} parallel={parallel}")
            wall = row.get("wall time (s)") or "-"
            try:
                sim_wall_times.append(float(wall))
            except (TypeError, ValueError):
                pass
            note = row.get("note") or ""
            tail = f" [{note}]" if note else ""
            mp_suffix = f"/mp={micro_planner}" if micro_planner != "DISABLE" else ""
            print(
                f"[phase 2/2] simulated {sim_done}/{total_sim} "
                f"({scenario_key} {planner}/{scheduler}/{guidance}/{executor}"
                f"{mp_suffix}, wall={wall}s){tail}",
                flush=True,
            )
    phase2_elapsed = time.perf_counter() - t_phase2
    sim_summary = _summarize_times("sim wall", sim_wall_times)
    phase2_tail = f" | {sim_summary}" if sim_summary else ""
    if phase2_elapsed > 0 and sim_wall_times:
        sim_parallelism = sum(sim_wall_times) / phase2_elapsed
        phase2_tail += f" | parallelism ≈ {sim_parallelism:.1f}x"
    print(
        f"[phase 2/2] done in {phase2_elapsed:.1f}s{phase2_tail}",
        flush=True,
    )

    rows.sort(
        key=lambda r: (
            r["scenario"],
            int(r["test id"]),
            r["planner type"],
            r["scheduler type"],
            r["graph guidance type"],
            r.get("executor", ""),
            r.get("micro planner", ""),
        )
    )
    ok_count = sum(1 for r in rows if not r.get("note"))
    fail_count = len(rows) - ok_count
    return rows, ok_count, fail_count


def _write_csv(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    # Динамические колонки (config.* и любые будущие ключи row, которых нет в
    # статическом списке) дописываются в хвост в стабильном сортированном порядке.
    base = set(MATRIX_CSV_FIELDNAMES)
    extra = sorted({k for r in rows for k in r.keys() if k not in base})
    with open(path, "w", newline="", encoding="utf-8") as cf:
        writer = csv.DictWriter(cf, fieldnames=MATRIX_CSV_FIELDNAMES + extra)
        writer.writeheader()
        writer.writerows(rows)


def _scenario_slug(scenario: str) -> str:
    cleaned = "".join(
        ch if (ch.isalnum() or ch in ("-", "_", ".")) else "_"
        for ch in scenario.strip()
    )
    return cleaned or "scenario"


def write_rows_csv(csv_path: Path, rows: list[dict]) -> list[Path]:
    """Пишет полный CSV по csv_path и по одному CSV на каждый сценарий.

    Per-scenario файлы кладутся в ту же папку, что и основной CSV,
    с именем ``<stem>_<scenario>.csv`` (для дефолтного
    ``results/benchmark_results.csv`` это ``results/benchmark_results_<scenario>.csv``).
    Возвращает список per-scenario путей (пустой, если rows пустой).
    """
    _write_csv(csv_path, rows)
    if not rows:
        return []

    per_scenario: dict[str, list[dict]] = {}
    for row in rows:
        per_scenario.setdefault(str(row.get("scenario", "")), []).append(row)

    written: list[Path] = []
    stem = csv_path.stem
    suffix = csv_path.suffix or ".csv"
    parent = csv_path.parent
    for scenario, scenario_rows in per_scenario.items():
        slug = _scenario_slug(scenario)
        out = parent / f"{stem}_{slug}{suffix}"
        _write_csv(out, scenario_rows)
        written.append(out)
    return written


def _dedup(items: list[str]) -> list[str]:
    seen: set[str] = set()
    out: list[str] = []
    for x in items:
        if x not in seen:
            seen.add(x)
            out.append(x)
    return out


def materialize_no_delay_input(
    inp: Path,
    scenario_key: str,
    dst_root: Path,
) -> Path:
    """Возвращает путь к копии inp с ``pDelay=0`` и сохранёнными ресурсами.

    driver.cpp читает ``mapFile``/``agentFile``/``taskFile`` относительно
    директории JSON (``base_folder``), поэтому просто переписать pDelay в /tmp
    и оставить оригинальный путь нельзя. Кладём JSON в
    ``dst_root/<scenario_key>/<orig.name>`` и симлинкуем все поддиректории
    оригинала (``maps/``, ``agents/``, ``tasks/`` и т.п.) — относительные пути
    из JSON разрешаются через симлинки. Возвращается путь нового JSON.
    """
    sub = dst_root / _scenario_slug(scenario_key)
    sub.mkdir(parents=True, exist_ok=True)
    src_dir = inp.parent
    for entry in src_dir.iterdir():
        if not entry.is_dir():
            continue
        link = sub / entry.name
        if link.is_symlink() or link.exists():
            continue
        link.symlink_to(entry.resolve())

    data = json.loads(inp.read_text(encoding="utf-8"))
    delay_cfg = data.get("delayConfig")
    if isinstance(delay_cfg, dict):
        delay_cfg["pDelay"] = 0.0
    out = sub / inp.name
    out.write_text(json.dumps(data, indent=4) + "\n", encoding="utf-8")
    return out


def materialize_scaled_delay_input(
    inp: Path,
    scenario_key: str,
    dst_root: Path,
    scale: float,
) -> Path:
    """Копия inp с ``pDelay *= scale`` (clamp [0,1]), ресурсы сохранены.

    Та же схема симлинков, что и ``materialize_no_delay_input`` (driver.cpp читает
    map/agent/task относительно директории JSON). Цель — калибровать локальный
    delay-прокси под скрытый eval-delay: JSON'ы карт держат pDelay-плейсхолдеры
    (maze 0.0003, room 0.01), а eval-delay выше; scale>1 поднимает интенсивность.
    scale=1.0 → байт-в-байт оригинал (кроме re-dump), не материализуем зря.
    """
    sub = dst_root / _scenario_slug(scenario_key)
    sub.mkdir(parents=True, exist_ok=True)
    src_dir = inp.parent
    for entry in src_dir.iterdir():
        if not entry.is_dir():
            continue
        link = sub / entry.name
        if link.is_symlink() or link.exists():
            continue
        link.symlink_to(entry.resolve())

    data = json.loads(inp.read_text(encoding="utf-8"))
    delay_cfg = data.get("delayConfig")
    if isinstance(delay_cfg, dict) and "pDelay" in delay_cfg:
        scaled = float(delay_cfg["pDelay"]) * scale
        delay_cfg["pDelay"] = min(1.0, max(0.0, scaled))
    out = sub / inp.name
    out.write_text(json.dumps(data, indent=4) + "\n", encoding="utf-8")
    return out


def _resolve_scenarios(
    repo: Path,
    scenario_names: list[str] | None,
    scenario_groups: list[str] | None,
    custom_input: Path | None,
) -> list[tuple[str, Path, str]]:
    """Собирает список сценарных батчей (scenario_key, abs_path, map_type).

    Порядок: сначала раскрытые groups, потом --scenarios, потом --input.
    Дубликаты по scenario_key отбрасываются.
    """
    collected: list[str] = []
    if scenario_groups:
        for grp in scenario_groups:
            if grp not in SCENARIO_GROUPS:
                raise ValueError(
                    f"Unknown --scenario-group: {grp}. "
                    f"Known: {', '.join(sorted(SCENARIO_GROUPS))}"
                )
            collected.extend(SCENARIO_GROUPS[grp])
    if scenario_names:
        # Имя сценария может быть и именем группы (simple/tunnel/dense/...).
        # Тогда раскрываем его в набор сценариев этой группы.
        for name in scenario_names:
            if name in SCENARIO_GROUPS:
                collected.extend(SCENARIO_GROUPS[name])
            else:
                collected.append(name)

    batches: list[tuple[str, Path, str]] = []
    for sk in _dedup(collected):
        if sk not in SCENARIOS:
            raise ValueError(
                f"Unknown scenario key: {sk}. "
                f"Known: {', '.join(sorted(SCENARIOS))}"
            )
        rel, map_type = SCENARIOS[sk]
        path = repo / rel
        if not path.is_file():
            raise FileNotFoundError(f"Missing file for scenario {sk}: {path}")
        batches.append((sk, path, map_type))

    if custom_input is not None:
        path = custom_input.resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Missing input file: {path}")
        batches.append(("custom", path, "CUSTOM"))

    return batches


def main() -> int:
    ap = argparse.ArgumentParser(
        description=(
            "Run lifelong benchmark over the Cartesian product of user-specified "
            "scenarios × planners × schedulers × graph-guidance types."
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Scenario groups (--scenario-group): "
            + ", ".join(sorted(SCENARIO_GROUPS))
            + "\nScenario keys (--scenarios): "
            + ", ".join(sorted(SCENARIOS))
        ),
    )
    ap.add_argument(
        "--scenarios",
        "--scenario",
        "-S",
        nargs="+",
        default=None,
        metavar="NAME",
        dest="scenarios",
        help=(
            "Имена сценариев из SCENARIOS (см. список в --help). Имя группы "
            "(simple|tunnel|maze|room|rand|dense|test-system|...) раскрывается в её "
            "набор: напр. `--scenario dense` = simple+tunnel+maze+room+rand (все "
            "малые карты). Можно сочетать с --input и --scenario-group."
        ),
    )
    ap.add_argument(
        "--scenario-group",
        nargs="+",
        default=None,
        metavar="GROUP",
        choices=sorted(SCENARIO_GROUPS),
        help=(
            "Пресеты-наборы: "
            + ", ".join(sorted(SCENARIO_GROUPS))
            + ". all=все сценарии, high-load=room-250/maze-80/random64-500, "
            "random-team=random-100..800, simple-team=simple-1..9, "
            "random64-team=random64-100..800+1000..3500, "
            "test-system=задачи eval-сервера из solution/readme/test_system.md "
            "(fulfill-A/B/C, room-A/B, rand-A, maze-A/B, iron, orz, bos) "
            "— у каждой свои teamSize/sim_ticks/-t/agentCounter; недостающие "
            ".agents и .tasks под нужное N сгенерированы скриптом "
            "scripts/generate_test_system_inputs.py. Кроме того, доступны "
            "(но НЕ входят в группу test-system) rand-B..rand-D — клоны "
            "(action_cost, plan_budget) каждой eval-задачи на random-64-64-10 "
            "с N=1500; передавать через --scenarios rand-B …"
        ),
    )
    ap.add_argument(
        "--input",
        type=Path,
        default=None,
        help="Свой JSON-проблема (в CSV попадёт как scenario=custom).",
    )
    ap.add_argument(
        "--planners",
        "-P",
        nargs="+",
        required=False,
        default=[(CONFIG_DEFAULT, None, None, None)],
        type=parse_planner_spec,
        metavar="NAME[(DEPTH[,LAMBDA,DECAY])]",
        help=(
            "Список планировщиков MAPF (LORR_PLANNER). Форматы: NAME, "
            "NAME(DEPTH) или NAME(DEPTH,LAMBDA,DECAY). DEPTH — глубина "
            "EPIBT-операций (LORR_EPIBT_DEPTH); без (DEPTH) берётся "
            "--epibt-depth. Депс допустим только для EPIBT-family: "
            + ", ".join(sorted(EPIBT_FAMILY_PLANNERS)) + ". "
            "LAMBDA/DECAY доступны только для EPIBT15-family ("
            + ", ".join(sorted(EPIBT15_FAMILY_PLANNERS)) + ") и уезжают "
            "в env LORR_EPIBT15_HM_LAMBDA / LORR_EPIBT15_HM_DECAY. "
            "Без них бинарь использует C++ defaults (0.5 / 0.99). "
            "Примеры: EPIBT EPIBT(4) EPIBT2(4) EPIBT15(6,1.0,0.95) PIBT. "
            f"Без флага → один прогон с {CONFIG_DEFAULT} (kDefaults из "
            "solution/src/utils/config.hpp; LORR_PLANNER не выставляется). "
            "Дубликаты НЕ удаляются — повторение даёт повторный прогон "
            "с уникальным test_id (удобно для усреднения шума)."
        ),
    )
    ap.add_argument(
        "--schedulers",
        nargs="+",
        required=False,
        default=[CONFIG_DEFAULT],
        choices=ALL_SCHEDULERS,
        metavar="NAME",
        help=(
            "Список планировщиков задач (LORR_SCHEDULER_TYPE). "
            f"Без флага → {CONFIG_DEFAULT} (kDefaults)."
        ),
    )
    ap.add_argument(
        "--guidances",
        "-G",
        nargs="+",
        required=False,
        default=[CONFIG_DEFAULT],
        choices=ALL_GUIDANCES,
        metavar="NAME",
        help=(
            "Graph guidance (LORR_GUIDANCE). Режимы: DISABLE (off, нейтральный GG); "
            "ENABLE (авто: файл guidance_graphs/<map>.txt если есть, иначе программный); "
            "FILE (всегда из файла, нет файла → нейтральный); PROGRAM (всегда программно "
            "GraphGuidance(map_type,map), файл игнорируется). "
            f"Без флага → {CONFIG_DEFAULT} (kDefaults)."
        ),
    )
    ap.add_argument(
        "--priority-fields",
        dest="priority_fields",
        nargs="+",
        default=None,
        choices=["DISABLE", "ENABLE", "FILE", "PROGRAM"],
        metavar="NAME",
        help=(
            "Agent-priority поле (LORR_PRIORITY_FIELD), зеркало --guidances: per-cell "
            "множители приоритета агентов (рисуется в editor.html, слой 'agent priority'). "
            "ENABLE (kDefaults): guidance_graphs/<map>_priority.txt, затем PRIORITY-блок "
            "<map>.txt, иначе программный построитель (WAREHOUSE перекрёстки ×100); "
            "FILE — только файл (нет блока → нейтрально); PROGRAM — только построитель, "
            "файлы игнорируются; DISABLE — off. Несколько значений → свип (через env-sweep: "
            "ячейки получают суффикс [priority_field=...]). Явный путь: LORR_LOAD_PRIORITY_FIELD."
        ),
    )
    ap.add_argument(
        "--traffic-flow",
        dest="traffic_flow",
        choices=["ENABLE", "DISABLE"],
        default=None,
        help=(
            "TrafficFlow follow-the-flow guide (LORR_TRAFFIC_FLOW), зеркало "
            "--guidances. ENABLE включает русло-гид (default reward 0.5) для всех "
            "ячеек; без флага → выключен (kDefaults, флагман байт-в-байт). Для A/B "
            "в одном прогоне используй --env-sweep LORR_TRAFFIC_FLOW=DISABLE,ENABLE."
        ),
    )
    ap.add_argument(
        "--dhm",
        dest="dhm",
        nargs="+",
        choices=["ENABLE", "DISABLE"],
        default=None,
        metavar="NAME",
        help=(
            "EPIBTX congestion-DHM (dynamic heuristic), зеркало --guidances. "
            "DISABLE → LORR_EPIBTX_DIJKSTRA_LAMBDA=0 + LORR_EPIBTX_STUCK_LAMBDA=0 "
            "(congestion-штраф выключен на всех картах). ENABLE → флагман-дефолты "
            "(dijkstra λ=6 на warehouse+random, stuck λ=3 на random; map-гейты "
            "dijkstra_random_only/warehouse и stuck_random_only сохраняются). "
            "Можно передать ОБА значения (напр. --dhm DISABLE ENABLE) — тогда это "
            "свип-ось: одна ячейка на значение (связная пара λ двигается вместе), "
            "имена ячеек получают суффикс [djl=..,stl=..]. Одиночное значение "
            "наследуется всеми ячейками через os.environ (как раньше, без суффикса). "
            "Без флага → kDefaults. --env-sweep тех же ключей переопределяет точечно."
        ),
    )
    ap.add_argument(
        "--steps",
        type=int,
        default=10000,
        help=(
            "Simulation steps (-s). Default 10000 (наша конвенция, см. "
            "run_remote.md). Применяется ко ВСЕМ сценариям и переопределяет в "
            "т.ч. табличные sim_ticks тест-системных сценариев "
            "(solution/readme/test_system.md). Передай явное значение, чтобы "
            "сменить (напр. --steps 500 для быстрого smoke тяжёлых задач)."
        ),
    )
    ap.add_argument(
        "--eval-ticks",
        action="store_true",
        dest="eval_ticks",
        help=(
            "Гнать тест-системные сценарии на ИХ ТАБЛИЧНОМ sim_ticks (eval-горизонт: "
            "maze-A 5000, maze-B 4000, room-A 3000, room-B 10000, fulfill-C 25000 и т.п. "
            "из TEST_SYSTEM_PARAMS), игнорируя --steps. Цель — приблизить локальный "
            "прогон к тест-системе: eval скорит на этих горизонтах, а дефолтные 10000 "
            "тиков искажают finished (room-A ×2, maze-B ×4). Обычные карты (без "
            "табличного значения) при этом берут --steps как обычно. Default off "
            "(конвенция проекта — 10000). Явный --steps НЕ переопределяет --eval-ticks."
        ),
    )
    ap.add_argument(
        "--plan-budget-ms",
        type=int,
        default=None,
        dest="plan_budget_ms",
        help=(
            "planCommTimeLimit (-t) в миллисекундах: бюджет на один вызов "
            "scheduler->plan() + planner->plan(). Без флага: обычные карты "
            "(simple/tunnel) берут дефолт 1000 мс; тест-системные — табличный "
            "plan_budget_ms из solution/readme/test_system.md. Явное значение "
            "переопределяет оба."
        ),
    )
    ap.add_argument(
        "--parallel",
        type=int,
        default=1,
        metavar="N",
        dest="parallel_cells",
        help=(
            "Сколько ячеек строится/симулируется одновременно (ThreadPoolExecutor). "
            "Независим от --threads: реальная нагрузка ≈ parallel * threads."
        ),
    )
    ap.add_argument(
        "--build-dir",
        type=Path,
        default=None,
        help="Корневой CMake build-каталог (default: <repo>/bench_build).",
    )
    ap.add_argument(
        "--build-jobs",
        type=int,
        default=None,
        metavar="J",
        help="cmake --build -j J на ячейку (default: CPU//parallel, до 32).",
    )
    ap.add_argument(
        "--incremental-build",
        action="store_true",
        help=(
            "Не сносить bench_build/ перед сборкой — cmake пересоберёт только "
            "изменившиеся .cpp/.hpp (~секунды vs ~50s полного rebuild). "
            "По умолчанию ВЫКЛЮЧЕН: bench_build/ удаляется и сборка идёт с нуля, "
            "это гарантирует отсутствие ABI-mismatch (см. build_once docstring). "
            "Включайте только когда уверены, что в .hpp не менялся layout struct'ов "
            "(меняли только тело функции в одном .cpp и т.п.)."
        ),
    )
    ap.add_argument(
        "--epibt-depth",
        type=int,
        default=3,
        help=(
            "Глубина EPIBT-операции по умолчанию для планеров без (DEPTH). "
            "Передаётся через env LORR_EPIBT_DEPTH (бинарник читает в "
            "shared_env_bridge.cpp). Планировщики, заданные как EPIBT(N)/EPIBT2(N)/... "
            "используют свой собственный N, --epibt-depth на них не влияет."
        ),
    )
    ap.add_argument(
        "--executors",
        nargs="+",
        choices=[CONFIG_DEFAULT, "ROLLING", "DEFAULT", "CHAIN_PUSH", "SMART", "LOOKAHEAD", "MICRO",
                 "SMART_CHAIN", "SMART_ADAPT", "SMART_BEST", "PRIORITY_TPG"],
        default=[CONFIG_DEFAULT],
        metavar="NAME",
        help=(
            "Runtime env LORR_EXECUTOR. DEFAULT — starter-kit. "
            "SMART — multi-step-aware с strict tpg invariant. "
            "SMART_CHAIN — SMART с chain-MCP в process_new_plan (атака на empty_staged). "
            "SMART_ADAPT — SMART с adaptive window_size по N агентов. "
            "SMART_BEST — combo SMART_CHAIN + SMART_ADAPT. "
            "PRIORITY_TPG — PIBT-style на executor-стадии: per-tick rebuild "
            "reservations, priority sort (близость к цели + staged-длина + "
            "anti-starvation age - delay penalty), greedy GO/STOP. Idea B5. "
            f"Без флага → {CONFIG_DEFAULT} (kDefaults)."
        ),
    )
    ap.add_argument(
        "--micro-planners",
        nargs="+",
        choices=ALL_MICRO_PLANNERS,
        default=[CONFIG_DEFAULT],
        metavar="NAME",
        help=(
            "Runtime env LORR_MICRO_PLANNER=<DISABLE|ENABLE>. Combined-трек only. "
            "При ENABLE Executor::next_command каждый тик прогоняет жадный 1-step "
            "lookahead по HM для каждого агента и перезаписывает первый элемент "
            "staged_actions[i], если найдено действие (FW/CR/CCR), которое "
            "снижает расстояние до цели И не конфликтует с per-tick cell-reservation. "
            "Аналогия с FPS в игре (см. solution/readme/todo.md §8.5): главный "
            "planner раз в planCommTimeLimit, executor — каждый тик. "
            "ВАЖНО: bypass'ит default executor's TPG (DEFAULT/SMART/ROLLING/CHAIN_PUSH "
            "значение игнорируется), поэтому требует --combined-mode "
            "(--disableStagedActionValidation), иначе Simulator падает на "
            "validate_staged_actions_prefix. "
            f"Без флага → {CONFIG_DEFAULT} (kDefaults)."
        ),
    )
    ap.add_argument(
        "--print-config-only",
        action="store_true",
        dest="print_config_only",
        help=(
            "Smoke-режим: lifelong печатает блок [config] и выходит до "
            "preprocess/simulate. Полезно для проверки, что бенчмарк "
            "корректно резолвит -s/-t/agentCounter/teamSize/ env-vars "
            "для всех сценариев — особенно для всей тест-системы "
            "(--scenario-group test-system). Передаёт --printConfigAndExit "
            "в lifelong; результаты в out_*.json не пишутся (CSV-строка "
            "будет иметь exit_code=0, но без throughput/finished_tasks)."
        ),
    )
    ap.add_argument(
        "--combined-mode",
        action="store_true",
        help=(
            "Передаёт --disableStagedActionValidation в lifelong. "
            "Combined-трек разрешает executor'у произвольно перезаписывать "
            "staged_actions, в отличие от Execution-трека, где Simulator "
            "проверяет «staged ⊆ prefix(prev + plan)» через validate_staged_actions_prefix "
            "(src/Simulator.cpp:47). Без этого флага --micro-planners ENABLE "
            "падает в первом же планинговом цикле. См. todo.md §8.5 первый пункт."
        ),
    )
    ap.add_argument(
        "--track",
        choices=["combined", "scheduler", "executor"],
        default="combined",
        help=(
            "Соревновательный трек: выставляет env LORR_TRACK для всех ячеек "
            "(config::apply_track_profile переводит planner/scheduler/executor/"
            "guidance в связку трека). combined (default) → kDefaults-флагман; "
            "scheduler → S-track (stock planner/executor, наш scheduler + fleet-"
            "throttle); executor → E-track (stock planner/scheduler, наш executor). "
            "Явные --planners/--schedulers/… сильнее профиля. Собирая сабмит на "
            "eval — меняй track в kDefaults (env на eval нет)."
        ),
    )
    ap.add_argument(
        "--executor-env",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help=(
            "Дополнительные env vars для executor'а (LORR_EXECUTOR_*). "
            "Флаг можно повторить. Значения подаются как-есть в env процесса lifelong "
            "и читаются в solution/src/executor/executor_rolling_policy_common.cpp::apply_env_overrides. "
            "Пример: --executor-env LORR_EXECUTOR_CHAIN_PUSH_MAX_DEPTH=8 "
            "--executor-env LORR_EXECUTOR_QUEUE_BYPASS=true."
        ),
    )
    ap.add_argument(
        "--env-sweep",
        action="append",
        default=[],
        metavar="KEY=v1,v2,...",
        help=(
            "Свип env-параметра. Флаг можно повторить — даёт декартово произведение "
            "по всем перечисленным ключам. Каждое значение становится отдельной ячейкой. "
            "Пример: --env-sweep LORR_EPIBT17_HM_AGG=LAST,MEAN,MAX --env-sweep LORR_EPIBT17_HM_CAP_RATIO=0.0,1.0,2.0 "
            "= 9 env-комбинаций на каждую (scenario × planner × scheduler) ячейку."
        ),
    )
    ap.add_argument(
        "--sanitize-address",
        action="store_true",
        help="CMake -DLORR_SANITIZE_ADDRESS=ON на ячейку.",
    )
    ap.add_argument(
        "--sanitize-thread",
        action="store_true",
        help="CMake -DLORR_SANITIZE_THREAD=ON на ячейку (ThreadSanitizer, ловит гонки).",
    )
    ap.add_argument(
        "--no-crash-stacktrace",
        action="store_true",
        help="CMake -DLORR_CRASH_STACKTRACE=OFF на ячейку.",
    )
    ap.add_argument(
        "--no-debug",
        action="store_true",
        help="CMake -DLORR_LOG_LEVEL=0 на ячейку: отключить логирование (по умолчанию бенч собирает на уровне DEBUG с выводом планера/scheduler в run_*.log).",
    )
    ap.add_argument(
        "--no-stats",
        action="store_true",
        help="CMake -DLORR_STATS=OFF: не собирать диагностику планнеров (счётчики/тайминги/гистограммы). По умолчанию бенч собирает с -DLORR_STATS=ON для анализа; флаг даёт submission-эквивалент (замер стоимости фичи).",
    )
    ap.add_argument(
        "--no-reassign",
        action="store_true",
        help="Runtime LORR_SCHEDULER_REASSIGN=0 на ячейку (reassign теперь default-ON).",
    )
    ap.add_argument(
        "--threads",
        type=int,
        default=1,
        metavar="N",
        help="get_config().threads внутри lifelong (передаётся как env LORR_THREADS=N). Default 1.",
    )
    ap.add_argument(
        "--limit-cells",
        type=int,
        default=None,
        metavar="N",
        help="Прогнать только первые N ячеек (product order), для smoke-проверки.",
    )
    ap.add_argument(
        "--keep-logs",
        action="store_true",
        help="Не удалять logs/ перед прогоном (по умолчанию очищается).",
    )
    ap.add_argument(
        "--delay",
        choices=["enable", "disable"],
        default="enable",
        help=(
            "Симуляторные delays (агент случайно стоит на месте по delayConfig). "
            "enable (default) — использовать оригинальный JSON как есть. "
            "disable — материализовать копию каждого input JSON в logs/inputs/<scenario>/ "
            "с pDelay=0 и симлинками на maps/agents/tasks; "
            "удобно для smoke-проверок без шума delay'ев."
        ),
    )
    ap.add_argument(
        "--delay-scale",
        type=float,
        default=1.0,
        dest="delay_scale",
        metavar="K",
        help=(
            "Множитель intensity delay: материализовать копии input'ов с pDelay×K "
            "(clamp [0,1]), ресурсы через симлинки (как --delay disable). Цель — "
            "калибровать локальный delay-прокси под СКРЫТЫЙ eval-delay (JSON держат "
            "плейсхолдеры: maze pDelay=0.0003, room 0.01; eval-delay выше → finished "
            "локально завышен, особенно на low-action_cost картах типа maze-B). "
            "1.0 (default) — оригинал. Несовместимо с --delay disable (K на нулевом "
            "delay бессмыслен)."
        ),
    )
    ap.add_argument(
        "--csv",
        type=Path,
        default=None,
        help=(
            "Выходной CSV (default: logs/benchmark_results.csv). "
            "В ту же папку пишутся per-scenario CSV с именем "
            "<stem>_<scenario>.csv."
        ),
    )
    ap.add_argument(
        "--heatmaps",
        choices=["none", "png"],
        default="none",
        help=(
            "Что писать в logs/heatmap_<tag>-{wait,visit,forward,rotate}.<ext>. "
            "none (default) — не писать вообще; "
            "png — PNG percentile-палитра (≤P5 green→P5-20 yellow→P20-50 orange→"
            "P50-80 red→P80-100 purple, walls чёрные) через "
            "analyze_run.write_traffic_heatmap_pngs. "
            "Рендеринг ~10-30s/cell на тяжёлых картах (fulfill-A 30k×10k агентов "
            "→ ~25s), поэтому по умолчанию выключено: heatmap'ы нужны только при "
            "GG-iteration loop, не при общих бенчмарках."
        ),
    )
    ap.add_argument(
        "--no-analyze",
        action="store_true",
        help=(
            "Пропустить per-agent motion-метрики (analyze_run): stuck%%/congestion/"
            "detour и т.п. На тяжёлых картах (iron 10000 агентов) analyze_run — "
            "однопоточный Python на десятки минут/часы на ячейку. С этим флагом "
            "берём только finished/throughput + action-breakdown (F/W/R/C) + "
            "pos/node miss из out.json. См. tooling/benchmark_scripts.md §iron."
        ),
    )
    ap.add_argument(
        "--heartbeat-interval",
        type=float,
        default=10.0,
        metavar="SEC",
        help=(
            "Интервал heartbeat-строк в stderr "
            "([hb] phase=build|sim elapsed=Xs ...). "
            "0 — выключить. Полезно при запуске через ssh, чтобы "
            "видеть, что процесс жив, даже когда нет других логов."
        ),
    )
    args = ap.parse_args()

    early_rc = _validate_args_early(args)
    if early_rc != 0:
        return early_rc

    # Трек — run-wide (не per-cell): выставляем LORR_TRACK в окружение процесса,
    # все ячейки наследуют его через os.environ.copy() в single_thread_run_env().
    # config::apply_track_profile переводит связку planner/scheduler/executor/
    # guidance в выбранный трек. combined = kDefaults-дефолт → env не трогаем.
    if args.track != "combined":
        os.environ["LORR_TRACK"] = args.track.upper()

    t_total_start = time.perf_counter()
    hb_stop = start_heartbeat(args.heartbeat_interval)
    try:
        return _run_main(args, t_total_start)
    finally:
        if hb_stop is not None:
            hb_stop.set()


def _validate_args_early(args: argparse.Namespace) -> int:
    """Проверяет args ДО запуска heartbeat и любых side effects (rmtree(logs/)).

    Делает раннюю проверку обязательных флагов и резолва сценариев, чтобы
    при пропуске --steps / --plan-budget-ms пользователь сразу видел чёткую
    ошибку, а не "тихое" сообщение на фоне heartbeat-ов.

    Возвращает 0 — всё ок, ненулевой rc — ошибка (в stderr уже выведена).
    """
    if args.scenarios is None and args.scenario_group is None and args.input is None:
        _print_arg_error(
            "не задан источник сценариев",
            details=[
                "Передайте хотя бы один из:",
                "  --scenarios <NAME ...>",
                "  --scenario-group <GROUP ...>",
                "  --input <PATH>",
            ],
        )
        return 2

    repo = repo_root()
    try:
        scenario_batches = _resolve_scenarios(
            repo, args.scenarios, args.scenario_group, args.input
        )
    except (ValueError, FileNotFoundError) as ex:
        _print_arg_error("не удалось разрешить список сценариев", details=[str(ex)])
        return 2

    if not scenario_batches:
        _print_arg_error(
            "после дедупликации список сценариев пуст",
            details=[
                "Проверьте --scenarios / --scenario-group: возможно, все ключи "
                "указывают на один и тот же сценарий и схлопнулись в дубликаты.",
            ],
        )
        return 2

    # --steps (дефолт 10000) и --plan-budget-ms (дефолт 1000 для обычных карт,
    # табличный для тест-системных) имеют значения по умолчанию, поэтому
    # обязательных sim-флагов больше нет — отдельная валидация не требуется.
    return 0


def _print_arg_error(headline: str, details: list[str] | None = None) -> None:
    """Печатает заметное сообщение об ошибке аргументов в stderr.

    Формат: рамка из `=`, префикс [bench] ERROR, опциональные details
    построчно. Все строки заканчиваются \\n, чтобы вывод не слипался с
    параллельными источниками (например, polling из run_remote.sh).
    """
    sep = "=" * 70
    lines = ["", sep, f"[bench] ERROR: {headline}", sep]
    if details:
        lines.extend(details)
        lines.append(sep)
    else:
        lines.append(sep)
    print("\n".join(lines), file=sys.stderr, flush=True)


def _run_main(args: argparse.Namespace, t_total_start: float) -> int:

    if args.threads <= 0:
        print("--threads must be a positive integer", file=sys.stderr)
        return 1

    executor_env: dict[str, str] = {}
    for item in args.executor_env:
        if "=" not in item:
            print(
                f"--executor-env ожидает формат KEY=VALUE, получено: {item!r}",
                file=sys.stderr,
            )
            return 1
        key, value = item.split("=", 1)
        key = key.strip()
        if not key:
            print(
                f"--executor-env: пустой KEY в {item!r}",
                file=sys.stderr,
            )
            return 1
        executor_env[key] = value

    env_sweep_axes: list[tuple[str, list[str]]] = []
    for raw in args.env_sweep:
        if "=" not in raw:
            print(f"--env-sweep: missing '=' in {raw!r}", file=sys.stderr)
            return 1
        k, v = raw.split("=", 1)
        vals = [s.strip() for s in v.split(",") if s.strip()]
        if not vals:
            print(f"--env-sweep: empty value list in {raw!r}", file=sys.stderr)
            return 1
        env_sweep_axes.append((k.strip(), vals))

    # --priority-fields — сахар над env-sweep осью LORR_PRIORITY_FIELD: ячейки
    # получают тег-суффикс [priority_field=...], конфиг виден в CSV через
    # config.priority_field.type (авто-колонка из out.json["config"]).
    if args.priority_fields:
        env_sweep_axes.append(("LORR_PRIORITY_FIELD", list(args.priority_fields)))

    env_combos: list[dict[str, str]] = [{}]
    for k, vals in env_sweep_axes:
        env_combos = [{**c, k: v} for c in env_combos for v in vals]

    if (
        args.scenarios is None
        and args.scenario_group is None
        and args.input is None
    ):
        print(
            "Нужен минимум один источник сценариев: "
            "--scenarios, --scenario-group или --input.",
            file=sys.stderr,
        )
        return 1

    repo = repo_root()

    try:
        scenario_batches = _resolve_scenarios(
            repo, args.scenarios, args.scenario_group, args.input
        )
    except (ValueError, FileNotFoundError) as ex:
        print(str(ex), file=sys.stderr)
        return 1
    if not scenario_batches:
        print("После дедупликации список сценариев пуст.", file=sys.stderr)
        return 1

    planners = list(args.planners)
    schedulers = _dedup(args.schedulers)
    guidances = _dedup(args.guidances)
    executors = _dedup(args.executors)
    micro_planners = _dedup(args.micro_planners)
    # --traffic-flow → глобальный LORR_TRAFFIC_FLOW (наследуется всеми ячейками
    # через os.environ.copy()). --env-sweep LORR_TRAFFIC_FLOW=... переопределяет
    # на конкретной ячейке (для A/B). Без флага env не ставится → kDefaults (off).
    if args.traffic_flow is not None:
        os.environ["LORR_TRAFFIC_FLOW"] = args.traffic_flow
    # --dhm → глобальные LORR_EPIBTX_DIJKSTRA_LAMBDA / LORR_EPIBTX_STUCK_LAMBDA
    # (наследуются всеми ячейками через os.environ.copy()), зеркало --traffic-flow.
    # DISABLE выключает congestion-DHM везде; ENABLE пинит флагман-λ (map-гейты
    # сохраняются). --env-sweep тех же ключей переопределяет на конкретной ячейке.
    if args.dhm is not None:
        dhm_preset = {
            "DISABLE": {"LORR_EPIBTX_DIJKSTRA_LAMBDA": "0", "LORR_EPIBTX_STUCK_LAMBDA": "0"},
            "ENABLE": {"LORR_EPIBTX_DIJKSTRA_LAMBDA": "6", "LORR_EPIBTX_STUCK_LAMBDA": "3"},
        }
        dhm_values = _dedup(args.dhm)
        if len(dhm_values) == 1:
            os.environ.update(dhm_preset[dhm_values[0]])
        else:
            env_combos = [
                {**dhm_preset[dhm_value], **combo}
                for combo in env_combos
                for dhm_value in dhm_values
            ]
    if "ENABLE" in micro_planners and not args.combined_mode:
        print(
            "[bench] warning: --micro-planners ENABLE без --combined-mode упадёт "
            "на validate_staged_actions_prefix; добавьте --combined-mode.",
            file=sys.stderr,
            flush=True,
        )

    logs_dir = repo / "logs"
    if logs_dir.is_dir() and not args.keep_logs:
        shutil.rmtree(logs_dir)
    logs_dir.mkdir(parents=True, exist_ok=True)

    # Per-scenario -s/-t для lifelong. У --steps есть дефолт 10000 (наша
    # конвенция), поэтому steps_overridden обычно True и sim_ticks=10000
    # применяется ко всем сценариям, в т.ч. переопределяя табличные значения
    # тест-системных. plan_budget_ms: для тест-системных без явного
    # --plan-budget-ms берётся табличный (TEST_SYSTEM_PARAMS /
    # solution/readme/test_system.md); обычные сценарии обязаны передать его
    # явно (проверено в _validate_args_early).
    scenario_overrides: dict[str, dict[str, int]] = {}
    test_system_scenarios = [sk for sk, _, _ in scenario_batches if sk in TEST_SYSTEM_PARAMS]
    steps_overridden = args.steps is not None
    plan_budget_overridden = args.plan_budget_ms is not None

    for sk, _, _ in scenario_batches:
        if sk in TEST_SYSTEM_PARAMS:
            cfg = TEST_SYSTEM_PARAMS[sk]
            # --eval-ticks: табличный (eval) горизонт, --steps игнорируется. Иначе
            # обычная конвенция (--steps дефолт 10000 переопределяет табличный).
            if args.eval_ticks:
                cell_sim_ticks = int(cfg["sim_ticks"])
            else:
                cell_sim_ticks = int(args.steps) if steps_overridden else int(cfg["sim_ticks"])
            scenario_overrides[sk] = {
                "sim_ticks": cell_sim_ticks,
                "plan_budget_ms": (
                    int(args.plan_budget_ms)
                    if plan_budget_overridden
                    else int(cfg["plan_budget_ms"])
                ),
            }
        else:
            # Обычный сценарий: --steps имеет дефолт 10000; у обычных карт нет
            # табличного plan_budget_ms, поэтому без явного --plan-budget-ms
            # берём дефолт 1000 мс. Тест-системные (ветка выше) при этом
            # сохраняют свой табличный budget.
            scenario_overrides[sk] = {
                "sim_ticks": int(args.steps),
                "plan_budget_ms": (
                    int(args.plan_budget_ms)
                    if args.plan_budget_ms is not None
                    else DEFAULT_PLAN_BUDGET_MS
                ),
            }

    if test_system_scenarios:
        notes_lines = []
        for sk in test_system_scenarios:
            cfg = TEST_SYSTEM_PARAMS[sk]
            ov = scenario_overrides[sk]
            ticks_repr = (
                f"{ov['sim_ticks']} (--eval-ticks: табличный eval-горизонт)"
                if args.eval_ticks
                else f"{ov['sim_ticks']} (--steps override)"
                if steps_overridden
                else str(ov["sim_ticks"])
            )
            budget_repr = (
                f"{ov['plan_budget_ms']} (--plan-budget-ms override)"
                if plan_budget_overridden
                else str(ov["plan_budget_ms"])
            )
            notes_lines.append(
                f"  {sk}: input={cfg['input']} "
                f"sim_ticks={ticks_repr} "
                f"plan_budget_ms={budget_repr}"
            )
        print(
            f"[test-system] {len(test_system_scenarios)} сценарий(ев) с "
            f"per-scenario -s/-t из solution/readme/test_system.md:\n"
            + "\n".join(notes_lines),
            flush=True,
        )

    # scenario_overrides теперь заполнен для каждого сценария, поэтому
    # `steps`-параметр run_benchmark_matrix как fallback не нужен — ставим
    # явный sentinel 0, чтобы было сразу видно, если кто-то его прочитает
    # помимо scenario_overrides.
    effective_steps = 0

    if args.delay == "disable":
        no_delay_root = logs_dir / "inputs"
        no_delay_root.mkdir(parents=True, exist_ok=True)
        materialized: list[tuple[str, Path, str]] = []
        for sk, p, mt in scenario_batches:
            new_path = materialize_no_delay_input(p, sk, no_delay_root)
            materialized.append((sk, new_path, mt))
        scenario_batches = materialized
        print(
            f"[delay] disable: материализовано {len(scenario_batches)} input(ов) "
            f"в {no_delay_root.relative_to(repo)} (pDelay=0)",
            flush=True,
        )
    elif args.delay_scale != 1.0:
        scaled_root = logs_dir / "inputs"
        scaled_root.mkdir(parents=True, exist_ok=True)
        materialized = []
        for sk, p, mt in scenario_batches:
            new_path = materialize_scaled_delay_input(p, sk, scaled_root, args.delay_scale)
            materialized.append((sk, new_path, mt))
        scenario_batches = materialized
        print(
            f"[delay] scale={args.delay_scale}: материализовано {len(scenario_batches)} "
            f"input(ов) в {scaled_root.relative_to(repo)} (pDelay×{args.delay_scale})",
            flush=True,
        )

    # CSV кладём в logs/ — отдельная results/ папка больше не используется,
    # всё-в-одном проще копировать на/с сервера. Если в logs/ остался старый
    # результат, он уже удалён выше через `shutil.rmtree(logs_dir)`.

    build_dir = args.build_dir or (repo / "bench_build")
    build_dir.mkdir(parents=True, exist_ok=True)

    parallel = max(1, args.parallel_cells)
    build_jobs = (
        args.build_jobs
        if args.build_jobs is not None
        else default_build_jobs(parallel, args.threads)
    )

    extra_cmake: list[str] = []
    if args.sanitize_address:
        extra_cmake.append("-DLORR_SANITIZE_ADDRESS=ON")
    if args.sanitize_thread:
        extra_cmake.append("-DLORR_SANITIZE_THREAD=ON")
    if args.no_crash_stacktrace:
        extra_cmake.append("-DLORR_CRASH_STACKTRACE=OFF")
    if args.no_debug:
        extra_cmake.append("-DLORR_LOG_LEVEL=0")
    # LORR_STATS включён по умолчанию для бенча (диагностика планнеров: счётчики
    # рекурсии/операций, тайминги фаз, гистограммы); --no-stats даёт
    # submission-эквивалент (без статистики) для замера её стоимости.
    extra_cmake.append("-DLORR_STATS=OFF" if args.no_stats else "-DLORR_STATS=ON")
    # LORR_THREADS теперь runtime — пробрасываем как env per-run.
    executor_env["LORR_THREADS"] = str(args.threads)
    if args.no_reassign:
        # reassign теперь RUNTIME-конфиг (default ON) — выключаем через env, не CMake.
        executor_env["LORR_SCHEDULER_REASSIGN"] = "0"

    matrix_jobs: list[tuple[
        int, str, int, str, str, str, str, float | None, float | None,
        dict[str, str],
    ]] = []
    test_id = 0
    for (planner_spec, scheduler, guidance, executor,
            micro_planner, env_extra) in itertools.product(
        planners, schedulers, guidances, executors,
        micro_planners, env_combos
    ):
        planner_base, planner_depth, planner_lambda, planner_decay = planner_spec
        cell_depth = planner_depth if planner_depth is not None else args.epibt_depth
        matrix_jobs.append(
            (
                test_id,
                planner_base,
                cell_depth,
                scheduler,
                guidance,
                executor,
                micro_planner,
                planner_lambda,
                planner_decay,
                dict(env_extra),
            )
        )
        test_id += 1

    if args.limit_cells is not None:
        matrix_jobs = matrix_jobs[: max(0, args.limit_cells)]

    if not matrix_jobs:
        print("Матрица пуста (нет комбинаций для запуска).", file=sys.stderr)
        return 1

    work: list[tuple[
        str, Path, str, int, str, int, str, str, str, str,
        float | None, float | None, dict[str, str],
    ]] = []
    for scenario_key, inp_path, map_type in scenario_batches:
        for (tid, planner, cell_depth, scheduler, guidance, executor,
                micro_planner,
                hm_lambda, hm_decay, env_extra) in matrix_jobs:
            work.append(
                (scenario_key, inp_path, map_type, tid, planner, cell_depth,
                 scheduler, guidance, executor, micro_planner,
                 hm_lambda, hm_decay, dict(env_extra))
            )

    print(
        f"scenarios={len(scenario_batches)} "
        f"planners={len(planners)} schedulers={len(schedulers)} "
        f"guidances={len(guidances)} executors={len(executors)} "
        f"micro_planners={len(micro_planners)} "
        f"env_combos={len(env_combos)} "
        f"cells_per_scenario={len(matrix_jobs)} total={len(work)}"
    )

    # --no-analyze → env-флаг, наследуется pool-воркерами (fork/spawn) и
    # читается в simulate_cell перед вызовом analyze_run.
    if args.no_analyze:
        os.environ["LORR_BENCH_NO_ANALYZE"] = "1"

    rows, _ok_count, fail_count = run_benchmark_matrix(
        repo,
        build_dir,
        logs_dir,
        work,
        parallel,
        build_jobs,
        extra_cmake,
        effective_steps,
        executor_env,
        combined_mode=args.combined_mode,
        scenario_overrides=scenario_overrides,
        print_config_only=args.print_config_only,
        write_heatmaps=args.heatmaps,
        incremental_build=args.incremental_build,
    )

    csv_path = (
        args.csv
        if args.csv is not None
        else (logs_dir / "benchmark_results.csv")
    )
    t_csv = time.perf_counter()
    per_scenario_paths = write_rows_csv(csv_path, rows)
    csv_elapsed = time.perf_counter() - t_csv
    print(
        f"Wrote {csv_path} ({len(rows)} rows) in {csv_elapsed:.2f}s; "
        f"scenarios={len(scenario_batches)} cells_per_scenario={len(matrix_jobs)}"
    )
    for p in per_scenario_paths:
        print(f"Wrote {p}")
    print(
        f"[total] benchmark.py wall time: {time.perf_counter() - t_total_start:.1f}s",
        flush=True,
    )

    return 0 if fail_count == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

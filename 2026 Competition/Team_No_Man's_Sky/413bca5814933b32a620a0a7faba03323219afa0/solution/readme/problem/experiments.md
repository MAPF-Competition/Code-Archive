# Журнал экспериментов

Локальные эксперименты через `scripts/run_remote.sh`: что пробовали, при каких
алгоритмах/настройках, и какой получили результат (**finished tasks** по
картам/группам). Цель — перед новым прогоном видеть, делали ли мы это раньше и с
каким исходом, чтобы не повторять и сравнивать честно.

**Отличие от [submission.md](submission.md):** тот — про отправленные на eval
сабмиты (relative eval-score, ретроспективно меняется). Здесь — **локальные**
прогоны (абсолютные finished tasks, наша метрика), часто под флагами/ablation,
многие НЕ идут в сабмит. Eval-timing/RAM обычно даёт БОЛЬШЕ tasks, чем локально
(напр. iron: local ~10k → eval 34952), поэтому local-числа сравнивать только с
local при тех же условиях.

> ⚠ **finished tasks зависит от условий прогона** (ticks, parallel, threads, GG,
> delay, plan-budget). Сравнивать строки можно ТОЛЬКО при совпадающих условиях
> (колонка «условия»). Между прогонами finished слегка плавает (anytime EPIBTX),
> schedule_errors стабильны.

## Как добавить запись

1. Прогнать: `./scripts/run_remote.sh --scenarios <...> [--threads N --parallel M] [--env-sweep KEY=val ...]`.
2. Сохранить CSV: `cp logs/benchmark_results.csv loop_ideas/<exp>/run.csv` (иначе следующий прогон перезапишет!).
3. Посчитать finished по группам:
   ```bash
   python3 -c "
   import csv; from collections import defaultdict
   r=list(csv.reader(open('logs/benchmark_results.csv'))); h=r[0]
   isc,ifin,iec=h.index('scenario'),h.index('finished tasks'),h.index('exit code')
   F=defaultdict(float); CR=0
   for x in r[1:]:
       sc=x[isc]; fx=x[ifin].strip()
       g='simple' if sc.startswith('simple-') else 'tunel' if sc.startswith('tunnel-') else 'dense'
       if fx=='' or x[iec].strip() not in ('','0'): CR+=1; continue
       F[g]+=float(fx); F['ALL']+=float(fx)
   print(dict(F),'crashes',CR)"
   ```
4. Дописать строку в таблицу ниже + детальную запись (конфиг, команда, вывод, путь к CSV).

## Группы и карты

- `simple` = simple-1..8; `tunel` = tunnel-2/4/8/10..28; `maze-A/B+room-A/B+rand-A/B/C/D` = maze-A/B + room-A/B + rand-A/B/C/D.
- Большие (отдельные прогоны): `iron` (10000 агентов, 3.4M клеток, parallel 1 / threads 30, RAM ~16GB),
  `fulfill-A/B/C` (warehouse 2500-10000, parallel 1 / threads 30), `orz` (~74GB RAM!), `bos`.
- Дефолт ticks = 10000. Флагман сейчас (kDefaults): **EPIBTX(3) / STEP / executor NONE (в STEP) / scheduler TOPK_HUNGARIAN_GREEDY / GG ENABLE**.

## Таблица: finished tasks (local)

| # | конфиг | GG | ticks | par/thr | simple | tunel | maze-A/B+room-A/B+rand-A/B/C/D | iron | источник |
|---|---|---|---:|---|---:|---:|---:|---:|---|
| E1 | EPIBTX(3) STEP **NONE** (flagman exec-off) | OFF | 10000 | 16/1 | 828 | 3845 | 26959 | — | run_step_full_fixed.csv |
| E2 | EPIBTX(3) SYNC_STEP **NONE** | OFF | 10000 | 16/1 | 1070 | 4736 | 27431 | — | run_syncstep_full.csv |
| E3 | **EPIBTX(3) STEP NONE, GG ON — ФЛАГМАН САБМИТА** | **ON** | 10000 | 16/1 † | **839** | **4191** | **35429** | **10365** | run_flagman_gg_enable.csv (+iron) |

† simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D — par16/thr1; iron гнался отдельно (par1/thr30, RAM ~16GB), тот же конфиг.
ИТОГ flagman (E3): simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D **ALL = 40459** + iron 10365; crashes=0, schedule_errors=0.

> E1/E2 — из executor×mode эксперимента (GG было OFF). Полная матрица
> executor (NONE + 6 policy) × {STEP,SYNC_STEP} × карта — в
> [../../../wiki/experiments/executor_in_step_matrix.md](../../../wiki/experiments/executor_in_step_matrix.md).
>
> **GG ENABLE vs OFF (E3 vs E1, EPIBTX STEP NONE, тот же набор simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D):**
> ALL 31632→40459 (**+27.9%**) — simple +1.3%, tunel +9.0%, maze-A/B+room-A/B+rand-A/B/C/D **+31.4%**. GG
> особенно сильно поднимает maze-A/B+room-A/B+rand-A/B/C/D; для сабмита GG=ENABLE обязателен.

## Детальные записи

### E1/E2 — executor × planner-mode (2026-06-08)
- **Гипотеза:** нужен ли executor-policy в STEP/SYNC_STEP.
- **Конфиг:** EPIBTX(3), GG OFF, depth 3, 10000 ticks, --parallel 16 --threads 1.
  `--executors PRIORITY_TPG LOOKAHEAD MICRO ROLLING CHAIN_PUSH SMART --env-sweep
  LORR_STEP_USE_EXECUTOR=0,1` (+ `LORR_PLANNER_MODE=SYNC_STEP` для E2).
- **Результат:** NONE (executor off) — лучший в обоих режимах. STEP NONE=31632,
  SYNC_STEP NONE=33237. Любой executor-policy хуже (LOOKAHEAD ближе всех: STEP
  −3.4%, SYNC −2.3%). Полная таблица + анализ: wiki/experiments/executor_in_step_matrix.md.
- **Вывод:** executor=NONE в STEP/SYNC_STEP (планер сам отдаёт согласованный horizon).
- **CSV:** loop_ideas/executor_in_step/run_step_full_fixed.csv, run_syncstep_full.csv.

### E3 — флагман сабмита (EPIBTX(3) STEP NONE, GG ENABLE) (2026-06-08)
Один конфиг = текущий kDefaults. Прогнан на двух наборах с разными par/thr.

- **simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D** (`run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1 --parallel 16`):
  839 / 4191 / 35429, **ALL=40459**, crashes=0, schedule_errors=0. CSV:
  loop_ideas/flagman_baselines/run_flagman_gg_enable.csv.
- **iron** (`run_remote.sh --scenarios iron --threads 30 --parallel 1`; iron огромный,
  RAM ~16GB → отдельный прогон): finished=**10365**, throughput=1.04, exit=0,
  schedule_errors=0, wall 807s. Не крашнул, не OOM.
- **iron-сравнение:** согласуется с историч. BlockPDB sweep @15000: bs16=3216,
  bs8=6810, **bs6=10183** (commit #30 `76a8515`). iron RAM ~16GB (не OOM-able на
  64GB eval). Eval-timing давал ~3.4× (#30 eval=34952). iron=true корректен.
- **GG:** GG ENABLE даёт +27.9% к GG OFF (E1) на simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D (см. заметку выше).

## Исторические эксперименты (другие условия — сравнивать осторожно)

- **Полная матрица алгоритмов** (EPIBTX/MSEPIBTX/EPIBT2-37 × DEFAULT/STEP/SYNC_STEP/TICK,
  GG ENABLE, depth 3, delay enable, 10k, parallel 32): [../planners/epibt_series_sweep.md](../planners/epibt_series_sweep.md).
  Лучшие: simple max=1017 (EPIBTX TICK), tunnel-2..24 max=4378 (EPIBTX SYNC_STEP),
  maze-A/B+room-A/B+rand-A/B/C/D max=37960 (EPIBT27 SYNC_STEP).
- **PlannerMode matrix** (MSEPIBTX/EPIBTX × DEFAULT/STEP/TICK, GG ENABLE, delay disable):
  [planners/planner_modes.md](../planners/planner_modes.md) §3 + [../../../wiki/experiments/planner_mode_matrix.md](../../../wiki/experiments/planner_mode_matrix.md).
  EPIBTX STEP maze-A/B+room-A/B+rand-A/B/C/D=40247 (+20% vs MSEPIBTX DEFAULT) на наборе 16 карт.
- **iron BlockPDB block_size sweep** @15000: bs16=3216, bs8=6810, bs6=10183 (#30 commit-message).
- **executor × STEP/SYNC_STEP × карта** (эта сессия): wiki/experiments/executor_in_step_matrix.md.
- Прочие wiki-эксперименты: [../../../wiki/experiments/README.md](../../../wiki/experiments/README.md).

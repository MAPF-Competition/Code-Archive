# Задача 29 — LNS-плато пакет: хвосты (wake-queue + WAIT-anchor cluster)

**Ветка:** `planning-46/lns-plateau-tails` @ 4c7e698 (код) + этот коммит (результаты).
**База:** `main @ d09e963`. ALNS-ядро planning-33 УЖЕ влито в main
(`LORR_PEPIBTX_ALNS` default-on, полный `AlnsOperator` enum, tail #1
`LORR_PEPIBTX_LNS_SKIP_ON_BEST` на месте) — поэтому ветвился от main, не от planning-33.

## Статус: отрицательный / в пределах шума

Title-тег: `[negative]`. Оба флага реализованы, компилируются, но на 2 прогонах
fulfill-A/B в STEP сигнал НЕ выходит за fulfill run-to-run шум. Оставлены default-off.

## Что реализовано (оба default-off, reversible, дефолт байт-в-байт)

1. **`LORR_PEPIBTX_LNS_WAKE_QUEUE` (LNS-03, commit-driven wake-queue).** После
   ЗАПИСАВШЕЙ коммит цепочки (`run_chain`/`run_set_chain`, LNS-фаза) кладёт в
   per-worker `ctx.follow_up` depth-0 occupant'ов 4-связных соседей ОСВОБОЖДЁННЫХ
   клеток (POS-слот overlay: `base` был реальным агентом, `cur` изменился), если
   сосед не на своём лучшем op. Прямая атака диагноза `noop_share≈0.998`
   («улучшение возможно только когда рядом освободилось»). Per-worker, не MPMC:
   хинты разбирают операторы replace/gap (`alns_run_replace` уже дренит follow_up).
   `enqueue_wake_neighbors()` в `pepibtx_lns2.cpp`.

2. **`LORR_PEPIBTX_ALNS_CLUSTER_WAIT_ANCHOR` (LNS-05, WAIT-якорь кластера).** D4
   `alns_run_cluster` якорит Chebyshev-окно на WAIT-агенте (`next_wait_agent`)
   вместо gap-агента; фоллбэк на gap/random при пустом WAIT-пуле.

## Тест (фулл-A/B STEP, within-run A/B, --parallel 2 --threads 16, 10k тиков)

Форс `LORR_PLANNER_MODE=STEP` (иначе флагман шлёт fulfill в SYNC_STEP, MT-LNS
starve'ится — находка задачи 1). finished = `numTaskFinished`.

**fulfill-A** (budget 5000ms):
| прогон | wake0 | wake1 | Δ |
|--------|------:|------:|---:|
| run1 (anchor=0) | 24531 | 25470 | **+3.83%** |
| run1 (anchor=1) | 24790 | 25660 | +3.51% |
| run2 (anchor=0) | 25196 | 25344 | **+0.59%** |

2-run wake: avg **+2.2%**, разброс 0.6..3.8% — ШИРОКИЙ, перекрывает fulfill MT-шум
(baseline между прогонами 24531→25196 = +2.7%).

**fulfill-B** (budget 900ms): wake0=35414 → wake1=35409 = **−0.01% (flat)**.

**WAIT-anchor** (1 прогон): fulfill-A +1.06% (wake=0) / +0.75% (wake=1); fulfill-B
−0.03% flat. Маргинально.

## Почему не сработало (выводы — чего больше не пробовать)

- **noop_share НЕ падает — растёт** (A: 0.9687→0.9701; B: 0.9938→0.9923±). Механизм
  оказался НЕ «меньше пустых итераций», а «БОЛЬШЕ коммитов» (`commits_ok_avg` +5..11%).
  Wake добавляет таргетированную работу в follow_up, но доля no-op среди неё та же —
  спатиальные соседи освобождённой клетки в среднем так же часто уже на лучшем op,
  как случайные. Диагноз «improvement only when neighbor freed» верен, но соседи
  освобождённой клетки — плохой прокси «кого разбудить»: настоящий бенефициар =
  агент, чей ЛУЧШИЙ op проходил через освобождённую клетку (reverse-lookup), а не
  тот, кто рядом стоит. 4-связные depth-0 соседи это не ловят.
- **fulfill-B headroom нет** (noop 0.994, budget 900ms) — extra commits никуда не
  конвертируются. Wake помогает только там, где у LNS есть бюджет крутиться (A, 5000ms).
- Итог: направление «commit-driven интенсификация» живо, но реализация через
  спатиальных соседей — шум. Следующая гипотеза (если возвращаться): будить по
  reverse-index «кто хотел эту клетку» (owner op'а, чей best-path включал freed cell),
  а не по географии.

## Не реализовано (обоснованно отложено, ALNS-default реальность)

- **#4 chain-repair кластера** — в ALNS УЖЕ есть: `alns_run_cluster`→`run_set_chain`
  делает multi-order repair с push-chain'ами. `run_cluster_chain` (first-fit greedy)
  живёт только в НЕ-ALNS `worker_loop_mt` (нужен `LORR_PEPIBTX_ALNS=0`) — не флагман.
- **#3 WAIT-only gate `run_cluster_chain`** — то же: не-ALNS путь. Флагман-аналог
  (WAIT-якорь для ALNS-кластера) реализован флагом #2 выше — маргинален.
- **#5 targeted sweeps / #6 power-order** — «serial», трогают construction-фазу /
  serial-LNS, не MT-LNS-фазу флагмана на fulfill. ROI низкий на eval-регрессе;
  тестировать нужно ALNS-off / construction-конфиги.

## Команды

```bash
# 2×2 (run1):
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --parallel 2 --threads 16 \
  --env-sweep LORR_PLANNER_MODE=STEP --env-sweep LORR_PEPIBTX_LNS_WAKE_QUEUE=0,1 \
  --env-sweep LORR_PEPIBTX_ALNS_CLUSTER_WAIT_ANCHOR=0,1 --build-jobs 32
# fulfill-A confirm (run2) и fulfill-B — те же без anchor-оси, по одному сценарию.
```

Сырьё: `bench_results/29_wake_plateau_20260713/` (out.json + NUMBERS.md).

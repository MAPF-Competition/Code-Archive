# LNS-плато пакет: event-driven поиск вместо random walk

**Приоритет P1 — атака на измеренный диагноз**: MT-LNS `noop_share ≈ 0.998` (99.8%
итераций впустую, iter1 pepibtx_quality); «улучшение возможно только когда рядом
освободилось». Гейт ставки: бенч LNS-01 из [задачи 27](27_zero_code_benches.md) (платит
ли MT-LNS-фаза на fulfill вообще; на dense/rand LNS доказан: +10-24% vs plain).
Механизмы: [planner-lns draft, идеи 02/03/04/05](../../../loop_ideas/idea_campaign_2026-07-02/drafts/planner-lns_draft.md),
[planner-core draft, идеи 01/06](../../../loop_ideas/idea_campaign_2026-07-02/drafts/planner-core_draft.md).

## Состав (все default-off; код писать заново — WIP-ветка `planning-32` удалена 07-03)

| # | Идея | Флаг |
|---|---|---|
| 1 | LNS-02 skip-on-best: O(1) relaxed-чтение `shared_desires_[r]==robot_desires[r][0]` до claim (+disable/пустой пул) | `LORR_PEPIBTX_LNS_SKIP_ON_BEST` |
| 2 | LNS-03 wake-queue: после закоммиченной цепочки будить depth-0 соседей освобождённых клеток (MPMC-кольцо хинтов + dedupe) | `LORR_PEPIBTX_LNS_WAKE_QUEUE` |
| 3 | LNS-05 WAIT-якоря кластеров: `run_cluster_chain` только при planned-WAIT якоре (порт serial-гейта) | `LORR_PEPIBTX_MT_CLUSTER_WAIT_ONLY` |
| 4 | LNS-04 chain-repair кластера: члены через `try_build_chain` (push наружу) вместо first-fit greedy | `LORR_PEPIBTX_MT_CLUSTER_CHAIN_REPAIR` |
| 5 | CORE-01 targeted sweeps (serial): после strict-конвергенции свип только {WAIT ∪ не-на-лучшем}, каждый K-й полный | `LORR_LNS_TARGETED_SWEEPS=K` |
| 6 | CORE-06 power-order кластера (S, фикс doc-lie: order перемешан shuffle'ом) | `LORR_LNS_CLUSTER_POWER_ORDER` |

Дальше по результатам: CORE-02 destroy-эскалация, LNS-08 плато-early-exit, CORE-05
pushed-WAIT (контрарная).

## Тест

dense-группа 10k p64×t1 env-sweep по одному флагу (noise floor ~1.5% Σ); победители →
fulfill-A/B 10k p4×t16 (+ rand-C где LNS главный рычаг). Acceptance: finished вне шума
И `mt_commit_noop_share` вниз (кол-во в out.json). Кластерные (3+4) — совместно с
`LORR_PEPIBTX_MT_CLUSTER_PROB_INV={8,16}`, факторизовано.

## Статус (2026-07-13, ветка planning-46/lns-plateau-tails @ 4c7e698)

Ядро (planning-33) влито в main; #1 `SKIP_ON_BEST` уже был. Реализовано и протестировано
на fulfill-A/B STEP (within-run A/B):
- **#2 `LORR_PEPIBTX_LNS_WAKE_QUEUE`** — ✅ реализован (`enqueue_wake_neighbors`,
  per-worker follow_up, не MPMC). ⚠️ **В ПРЕДЕЛАХ ШУМА**: fulfill-A wake 2-run
  +3.83%/+0.59% (avg +2.2%, разброс перекрывает fulfill MT-шум); fulfill-B flat.
  `noop_share` НЕ падает — растёт (механизм = больше коммитов). default-off.
- **#3 (флагман-аналог) `LORR_PEPIBTX_ALNS_CLUSTER_WAIT_ANCHOR`** — ✅ реализован
  (WAIT-якорь для ALNS `alns_run_cluster`, не для не-ALNS `run_cluster_chain`).
  Маргинал (~+1% A, flat B). default-off.

Отложено (ALNS default-on → трогают неактивные на fulfill-флагмане пути):
- **#4 chain-repair кластера** — уже реализовано в ALNS: `alns_run_cluster`→`run_set_chain`
  = multi-order push-repair. Флаг `LORR_PEPIBTX_MT_CLUSTER_CHAIN_REPAIR` для не-ALNS
  `run_cluster_chain` (нужен `LORR_PEPIBTX_ALNS=0`) — не заводил.
- **#3 (буквальный) `LORR_PEPIBTX_MT_CLUSTER_WAIT_ONLY`** — тот же не-ALNS путь, не заводил.
- **#5 `LORR_LNS_TARGETED_SWEEPS` / #6 `LORR_LNS_CLUSTER_POWER_ORDER`** — «serial» /
  construction-фаза, не MT-LNS-фаза флагмана на fulfill. ROI низкий, не заводил.

Разбор: `loop_ideas/night_2026-07-13_campaign/task29_lns_plateau_tails.md`,
`readme/planners/results.md`, сырьё `bench_results/29_wake_plateau_20260713/`.

# 43. Hindrance-tiebreak при выборе op (PIBT preference construction)

**Источник:** [Lightweight and Effective Preference Construction in PIBT, arXiv:2505.12623](https://arxiv.org/html/2505.12623v1)
(SOCS 2025). EPIBT — PIBT-семейство → метод переносится напрямую.

**Контекст:** literature-ресёрч 2026-07-08 (юзер: «глянь как люди пишут качественный LNS
для PIBT/EPIBT»). Step-1 baseline на снапшот-стенде показал, что чистое destroy/repair-качество
LNS у ПОТОЛКА (разбор: [loop_ideas/epibtx_lns_improve/2026-07-08_paper_ideas_baseline.md](../../../loop_ideas/epibtx_lns_improve/2026-07-08_paper_ideas_baseline.md)),
но **улучшение PIBT-preference (tiebreak) — отдельная ось**, дающая в статье самый большой lifelong-эффект.

## Идея

При ранжировании кандидатных op агента добавить ВТОРИЧНЫЙ ключ сортировки — **hindrance**:
сколько соседних агентов этот ход блокирует. Лексикографически `⟨smart_dist, hindrance, ε⟩`.

Формула статьи (Algorithm 2), адаптация на первый шаг op: для кандидата-хода `u` агента `i`
считаем число соседей `j` (смежных с текущей позицией `i`), которым `u` мешает:
`hindrance(u) = |{ j смежный : u ≠ pos(j) ∧ dist(u, g_j) < dist(pos(i), g_j) }|`
(ход `u` занимает клетку, которая соседу `j` была бы ближе к его цели). Предпочитаем меньший.

Overhead: `O(Δ)` на кандидата (Δ=степень графа, ~4-6). Response ≤10ms в статье.

## Reported-эффект (статья)

- **Lifelong random (400 агентов): ≥40% throughput** над vanilla PIBT (hindrance).
- One-shot warehouse 4000 агентов: ~20% sum-of-costs; dense 10-20%; extreme (|A|/|V|=1)
  hindrance 100% success где vanilla падает.
- Hindrance консистентно сильнее regret (задача 44); HR (hindrance→regret) — лучший one-shot.

## Хук в коде

`robot_desires[r]` строится/сортируется по smart_dist (EPIBT op-pool). Добавить hindrance как
доп-ключ. Точки: построение/сортировка пула (`epibtx.cpp` recompute/init robot_desires; см.
`gait_tiebreak`/`stuck_tiebreak` — уже есть tiebreak-инфраструктура, hindrance аддитивен).
**Важно:** `robot_desires[r]` перебирается и в базовой постройке (`build_impl`), и в LNS-repair
(single `try_build`, MT `try_build_chain` pepibtx_lns2.cpp:643) → **изменение доходит до
MT-флагмана**, который крутит fulfill. Считать hindrance на ПЕРВОМ шаге op (op_poses_path[0]).

Флаг `LORR_EPIBTX_HINDRANCE_*` (lambda/вкл), default-off → байт-в-байт. Гейтинг по типу карты —
в `test_config_override` (не `if(map_type)` в планере).

## Fit / риск (честно)

- **EPIBTX4** (пере-сортировка `robot_desires` по dist-вариантам) = НЕГАТИВ (PR #24, задача 15):
  candidate-order = локальный оптимум. НО там сигнал был distance-based; **hindrance —
  другой класс** (neighbor-blocking), статья показывает что работает где distance не хватает.
  Всё равно осторожно: A/B обязателен, легко может повторить EPIBTX4-негатив.
- **PriorityField/AgentPriority** (шипнут, PR #31) — cell-based приоритет; hindrance move-based,
  ортогонален. Проверить взаимодействие (оба множат/сортируют).
- Короткий горизонт EPIBT: hindrance на первом шаге op — прямой аналог статьи (next-timestep).

## План

1. Реализовать hindrance-tiebreak под флагом default-off (op-pool sort key), compile-smoke.
2. Lifelong A/B (flag 0 vs 1): **fulfill-A/B** (p4×t16, 10k, real delay) + dense-regression
   (p64×t1) по numTaskFinished. Порог: плюс вне шума (fulfill 1-run ~1-3%).
3. Если плюс → свип lambda, проверить orz/iron/bos не регрессят → PR. Если негатив → раздел
   «Выводы» (тот же ли механизм что EPIBTX4).

**Критерий успеха:** fulfill numTaskFinished ↑ вне шума без регресса dense/структурных.
**Приоритет: P1** — наибольший reported lifelong-эффект из литературы, дёшево, доходит до флагмана.

---

## РЕЗУЛЬТАТ (2026-07-08, campaign iter1+iter2): ❌ НЕГАТИВ. ОСЬ ЗАКРЫТА.

Реализованы и протестированы ОБЕ формы (флаги default-off, reversible, оставлены):
- **iter1 аддитивная** (`LORR_EPIBTX_HINDRANCE_LAMBDA`, штраф в get_smart_dist_IMPL):
  dense grand **−26%/−38%/−46%** (λ=1/2/4), монотонно на ВСЕХ группах (maze −80%, tunnel
  −59%, room −33%, rand −18%). Давит forward-прогресс + травит objective.
- **iter2 faithful tiebreak** (`LORR_EPIBTX_HINDRANCE_TIEBREAK`, сорт ⟨endpoint_HM, hindrance,
  smart_dist⟩ в init_robot_desires, objective НЕ трогает): dense EPIBTX grand **−42.8%**
  (maze −87%, tunnel −72%, rand −36%, simple −37%, room −29%).

**Корневая причина:** hindrance-preference («избегай ходов к целям соседей») из статьи
2505.12623 хорош в one-shot/low-density PIBT, но АНТИ-throughput в плотном lifelong EPIBTX:
продуктивный прогресс необходимо идёт в общее goal-пространство (цели повсюду / за горлышком
коридора), наказание за это = паралич. endpoint_HM-ничьих много → hindrance стабильно
выбирает менее продуктивный op. Тот же класс, что EPIBTX4 (PR #24), consider-gate.

fulfill НЕ гоняли — dense-сигнал однозначен (обе формы, все группы, монотонно). Детали +
таблицы: [CAMPAIGN_LOG.md](../../../loop_ideas/epibtx_lns_improve/CAMPAIGN_LOG.md).
**Вычёркиваем:** любые preference/objective-штрафы за «движение к чужим целям».

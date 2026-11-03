# Улучшить objective-метрику, которую максимизирует LNS

## Проблема (по коду)

EPIBTX / EPIBTX_LNS / PEPIBTX(_LNS) оптимизируют ОДНУ скалярную метрику `cur_score`:

```
cur_score = Σ_r  (smart_dist_dp[r][0] − smart_dist_dp[r][desired[r]]) · robot_power[r]
```

— сумма **одношагового прогресса-к-цели каждого агента** за горизонт планирования,
взвешенная по `robot_power`.

Код:
- слагаемое: [`pepibtx_lns2.cpp:277`](../../src/planner/pepibtx/pepibtx_lns2.cpp)
  (`chain_add_path`: `score_diff = smart_dist[r][0] − smart_dist[r][desired]`,
  `score_delta += score_diff · robot_power[r]`); симметрично `chain_remove_path` (:321).
  Аналог в флагмане — `EPIBTX::update_score` / `add_path`.
- `smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired)` — эвристическая
  дистанция агента r до цели при выборе op `desired` ([`epibtx.cpp`](../../src/planner/epibtx/epibtx.cpp)).
- `robot_power[r]` — вес по приоритету / near-goal-deprio ([`epibtx.cpp:778+`](../../src/planner/epibtx/epibtx.cpp)),
  default 1.0.
- accept-гейт LNS: `consider()` / `chain_consider()` сравнивает `score_delta` с 0.

## Почему метрика слабая

1. **Одношаговая и статичная.** Меряет «насколько каждый агент стал ближе к цели
   на этом горизонте», а НЕ как агенты реально двигаются по времени (поток,
   координация, пропускная способность узких мест). Это прокси к throughput
   (`numTaskFinished`), но прокси плохой.
2. **Сепарабельна по агентам** (Σ независимых слагаемых) → нет члена за
   congestion / встречный трафик / выстраивание в русло. Два плана с равной Σ
   могут иметь совершенно разный фактический throughput.
3. **Геймабельна** (подтверждено): см. [[project_epibtx_score_gate]] — one-step
   score «лжёт». `consider`-гейт (accept только `score_delta ≥ 0`) запрещает
   sacrificial-ходы (агент отступает, чтобы дать колонне пройти туннель), хотя
   они throughput-ПОЛОЖИТЕЛЬНЫ → tunnels −99%. Т.е. оптимум метрики ≠ оптимум
   throughput. (Именно из-за этого фаза ПОСТРОЙКИ PEPIBTX была переведена на
   feasibility-accept без гейта — planning-26; LNS-фаза всё ещё на этой метрике.)

## Что сделать (направление)

Спроектировать objective, который **коррелирует с фактическим `numTaskFinished`**
лучше, чем Σ одношаговых дистанций. Кандидаты (каждый — default-off, замер через
run_remote.sh, A/B vs текущая метрика на dense + fulfill):
- **Congestion-aware член:** штраф за прохождение через перегруженные клетки
  (реюз movement-heatmap / DHM congestion-сигнала, уже есть в проекте).
- **Flow / русло-alignment:** награда за движение вдоль TrafficFlow-guide
  (реюз `tflow_follow` инфраструктуры).
- **Multi-step / lookahead:** оценивать не одношаговую дистанцию, а ожидаемый
  прогресс за несколько тиков (учитывает, разрулится ли затор).
- **Non-separable throughput-term:** член, явно поощряющий «сколько агентов
  СДВИНУЛОСЬ продуктивно», а не сумму потенциалов.

## Acceptance / методология

- Метрику считать удачной ТОЛЬКО если A/B даёт `numTaskFinished` вне шума
  (dense ~2.5%, fulfill 1-run ~1-3%) на нескольких картах — НЕ по росту самой
  метрики (она и есть подозреваемая).
- Опасность: новая метрика может быть так же геймабельна. Состязательно
  проверить на tunnel (где старая ломалась) и на open-rand (где sacrificial-lock).
- Связано: [[project_epibtx_score_gate]] (consider-гейт, one-step-лжец, LNS post-greedy
  consider +17%), [[project_dense_noise_floor_flagship_ceiling]] (uniform_power win),
  планинг-26 (feasibility-accept в постройке). Если был `NEXT_SESSION_METRIC_PROMPT.md` —
  свести сюда.

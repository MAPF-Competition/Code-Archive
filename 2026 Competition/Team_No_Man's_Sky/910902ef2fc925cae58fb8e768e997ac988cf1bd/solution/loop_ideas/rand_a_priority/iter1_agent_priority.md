# rand-A improvement — iter1: agent-priority (2026-07-06)

Baseline (лучший из mode×depth свипа): **EPIBTX_LNS d4 STEP = 17708** (mean 4 сэмпла rand-A{,-2,-3,-4}).

## Гипотеза
На RANDOM приоритет агентов = `robot_power[r] = power0(rank) ^ robot_power_exponent`, exp=3.0 (крутой).
Крутой приоритет → sacrificial-lock (LNS `consider()` отвергает разблокировку хвостов с весом ~0.001).
Прошлый выигрыш: `obj_uniform_power` (вес=1 всем) = **+6.67% на random**, НО мерился на СТАРОМ d3-baseline
и остаётся default-off. Проверяем, переносится ли на новый d4-STEP-baseline и как ведёт себя спектр
крутизны приоритета.

## Эксперимент (iter1) — 2×2, всё default-off/reversible
- axis uniform: `LORR_EPIBTX_OBJ_UNIFORM_POWER` = 0 (baseline) / 1 (hard-flat, вес=1)
- axis exponent: `LORR_EPIBTX_ROBOT_POWER_EXPONENT` = 3.0 (baseline) / 1.0 (мягко-плоский)
- fixed: planner EPIBTX_LNS d4, mode STEP
- сценарии rand-A{,-2,-3,-4}, 10k, budget 250, p16 t4
Ячейки: baseline(exp3,uni0) / soft(exp1,uni0) / hard-uniform(uni1)×2.

Порог значимости: rand within-run ~0.4%, between ~2.5%; 4 независимых сэмпла → дельта вне ~1.5% = сигнал.

## Дальше (iter2, зависит от iter1)
- heat-based priority `LORR_EPIBTX_HEAT_PRIORITY_LAMBDA` (default 0, gated random_only) — приоритет по загруженности клетки.
- targeted `LORR_EPIBTX_OBJ_STUCK_FLATTEN_THR` — поднять вес ТОЛЬКО застрявшим хвостам (точечный uniform).

## РЕЗУЛЬТАТ iter1 (2026-07-06) — ✅ ВЫИГРЫШ
baseline (uniform=0, exp=3) = 17674 (≈17708, воспроизводит).
| uniform | exp | MEAN | vs base |
|---:|---:|---:|---:|
| 0 | 3.0 | 17674 | — |
| 0 | 1.0 | 18493 | +4.64% |
| 1 | 3.0 | 18854 | +6.68% |
| **1** | **1.0** | **18954** | **+7.24%** 🏆 |
Вывод: `obj_uniform_power` уплощает ВЕС в objective (вес=1) → +6.68% (воспроизводит старый +6.67%
на новом d4-STEP). robot_power_exponent всё ещё влияет на ПОРЯДОК обработки (order сортируется по
rank^exp), потому exp=1 поверх uniform даёт ещё +0.5%. Лучшее = uniform=1 + exp=1 = 18954 (+7.24%
над baseline, +7.0% над прежним best 17708). Шиппабельная форма: OBJ_UNIFORM_POWER=1 +
OBJ_UNIFORM_POWER_RANDOM_ONLY=1 (гейт на random, прочие карты не тронуты). Разброс 4 сэмплов ~1% → вне шума.

## iter2 — плоский order + heat-priority (запущен)
fixed uniform=1. axis exponent {1.0, 0.5}; axis heat_priority_lambda {0.0, 4.0, 8.0}. Вопрос: ещё
более плоский порядок обработки (exp<1) и/или heat-based приоритет (по загруженности клетки) двигают
выше +7.24%?

## РЕЗУЛЬТАТ iter2 (2026-07-06) — heat-priority +~0.7% поверх uniform+exp1
uniform=1 fixed. Baseline-якоря: uniform0exp3=17674, iter1-best uniform1exp1=18954.
| exp | heat_λ | MEAN | vs17674 | vs18954 |
|---:|---:|---:|---:|---:|
| **1.0** | **4.0** | **19150** | **+8.35%** | +1.03% |
| 0.5 | 8.0 | 19140 | +8.30% | +0.98% |
| 1.0 | 8.0 | 19118 | +8.17% | +0.87% |
| 0.5 | 4.0 | 19083 | +7.97% | +0.68% |
| 1.0 | 0.0 | 19014 | +7.58% | +0.32% |
| 0.5 | 0.0 | 18925 | +7.08% | −0.15% |
Вывод: heat_priority_lambda≈4 (насыщается к 8) даёт ещё ~+0.7% (congestion-aware порядок обработки);
exp=0.5 НЕ лучше exp=1 (order-плоскость исчерпана на exp=1). Лучшее накопленное = uniform=1 + exp=1 +
heat_λ=4 = **19150 (+8.35% над 17674)**. heat на грани шума (~1%), но консистентен по exp. Основной
робастный выигрыш = uniform (+6.68%) + exp=1 (+0.5-0.9%); heat = бонус.

## iter3 — congestion-рычаги на приоритетно-уплощённом baseline (запущен)
fixed uniform=1, exp=1, heat_λ=4. axis dijkstra_lambda {6(base),9,12}; axis stuck_lambda {3(base),5}.
Вопрос: после уплощения приоритета landscape изменился — хотят ли dijkstra/stuck другую силу?

## РЕЗУЛЬТАТ iter3 (2026-07-06) — congestion исчерпан (дефолты оптимальны)
fixed uniform=1, exp=1, heat_λ=4. dj6/st3 = 19078 (=19150 в пределах шума 0.4%).
| dijkstra_λ | stuck_λ | MEAN | vs19150 |
|---:|---:|---:|---:|
| 6 | 3 | 19078 | −0.38% |
| 9 | 3 | 18742 | −2.13% |
| 6 | 5 | 18731 | −2.19% |
| 12 | 3 | 18505 | −3.37% |
| 9 | 5 | 18453 | −3.64% |
| 12 | 5 | 18122 | −5.37% |
Вывод: после уплощения приоритета усиление congestion-штрафов только ВРЕДИТ (uniform уже
максимизирует движение → доп. штраф тормозит). Дефолты dj=6/stuck=3 оптимальны. Ось закрыта.

## РЕЗУЛЬТАТ iter4 (2026-07-06) — ✅ dist_compress_scale +2.6%, prune нейтрал
fixed uniform=1, exp=1, heat_λ=4. Свип dist_compress_scale × lns_prune_prob.
| scale | prune | MEAN |
|---:|---:|---:|
| 12 | 0.0/0.15 | 19226/19272 |
| **16** | 0.0/0.15 | **19762/19752** |
| 20 | 0.0/0.15 | 19666/19749 |
Вывод: `dist_compress_scale` 12→16 = **+2.6%** (плато 16-20, пик ~16), стакается поверх приоритета
(random-only gated → прочие карты не тронуты). `lns_prune_prob` нейтрален (шум, оставляем 0). Новый
лучший = uniform=1 + exp=1 + heat=4 + dist_compress_scale=16 ≈ **19762 (+11.8% над 17674, +23% над
исходным флагманом PEPIBTX_LNS(3) STEP=16054)**.

## iter5 — тонкий свип dist_compress_scale {14,16,18} (запущен), закрепить пик

## A/B EPIBTX_LNS vs PEPIBTX_LNS (оба на полном оптимизированном конфиге, 2026-07-06)
d4 STEP + uniform=1 exp=1 heat=4 dist_compress=16:
| planner | MEAN | solve_ms |
|---|---:|---:|
| EPIBTX_LNS | 19695 | 2.8 |
| PEPIBTX_LNS | 19409 | 447 |
PEPIBTX_LNS vs EPIBTX_LNS = **−1.45%** (EPIBTX_LNS выигрывает на всех 4 сэмплах). Причина: PEPIBTX_LNS
solve=447ms пробивает budget 250ms (STEP-планы устаревают), MT-ALNS заточен под большие карты/budget.
Гэп сузился с −4.1% (голый) до −1.45% (прокачанный), знак не поменялся.

## SHIPPED: RAND override (2026-07-06) — держим единый флагман PEPIBTX_LNS
Решение юзера: override на PEPIBTX_LNS (не EPIBTX_LNS), чтобы не плодить hybrid-планер по map_type.
`config::test_config_override` case RAND: planner_mode→STEP (был SYNC_STEP), + epibt_depth=4,
robot_power_exponent=1.0, obj_uniform_power=1, heat_priority_lambda=4.0, dist_compress_scale=16.0
(+ прежний active_nearest_fraction=0.6 для S-track). Расширены TestConfigOverride + сеттеры
(config.cpp) + apply_test_config_overrides (shared_env_bridge.cpp, env-precedence: явный LORR_* сильнее).
**Верификация чистым флагманом (без env-pinов), rand-A×4:** override сам поднял depth=4/mode=STEP/
uni=1/exp=1/heat=4/dc=16, MEAN=**19333** (=A/B 19409 в пределах шума). vs прежний rand-флагман
(PEPIBTX_LNS d3 SYNC) 16224 = **+19.2%**. Байт-в-байт off-rand (override только TestType::RAND);
откат LORR_TEST_OVERRIDES=0.

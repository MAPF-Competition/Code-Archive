# iter4 — итерация 2 (track A: objective reshape)

## Предпосылка (из iter1 диагностики)
greedy 20156 → single-LNS 24818 (+23%) → portfolio-12 25027 (+0.84% над single). Поиск НАСЫЩЕН
(B1/B2 дали ноль). **Единственный рычаг пробить потолок ~24940 — менять ОБЪЕКТИВ.** → track A.

## A2 (arrive-bonus) — реализация
`LORR_EPIBTX_OBJ_ARRIVE_BONUS=λ` (default 0). В `update_score` (epibtx.cpp после OBJ_FOLLOW):
бонус `λ·ops·32·power`, если op endpoint достигает цели (`HM(endpoint,target)==0`) И агент сейчас НЕ
на цели (гард от gaming WAIT-на-цели). Масштаб `ops·kGaitLevels` = одна HM-клетка → λ~O(1).
Telescoping-safe (чистая функция (r,desired) — target/HM/позиции статичны весь build+LNS → byte-exact
rollback). default-off byte-identical. Мотив: throughput=ЗАВЕРШЕНИЯ; arriving — уже max-progress op,
но бонус склоняет LNS ВЫТЕСНЯТЬ других ради завершения near-goal агента (разрешение контенции).

## A/B 4: A2 λ-свип {0,1,4} (within-run, 1 выборка)
| арм | arrive_bonus λ | finished | vs control |
|---|---|---|---|
| control | 0 | 24813 | — |
| A2 | 1 | 24936 | +123 (+0.50%) |
| A2 | 4 | 24877 | +64 (+0.26%) |

Оба A2-арма > control; пик λ=1; dose-response (0<4<1) — слабый признак реального эффекта.
**КАВЕАТ:** control 24813 — на нижней границе portfolio-разброса (наблюдалось 24813-25027), т.е.
возможно «контролю не повезло», а λ=1 (24936) — обычный portfolio. Ловушка одной выборки (как B1/B2,
где single-positive оказался шумом на репликах). → confirming.

## A/B 5: A2 λ=1 vs control ×3 реплики — ЗАВЕРШЕНО → НЕГАТИВ
`--env-sweep LORR_EPIBTX_OBJ_ARRIVE_BONUS=0,1 --planners PEPIBTX_LNS ×3` (2 арма × 3 реплики = 6 cells).

| арм | реплики | mean |
|---|---|---|
| control (ab=0) | 24858, 24958, 24881 | **24899** |
| A2 λ=1 (ab=1) | 24900, 24847, 24845 | **24864** |

**A2 − control = −35 (−0.14%) — НЕГАТИВ (слегка в минус, в пределах шума).** Свиповый +0.5% был
целиком невезением control-арма (24813 аномально низкий; истинный control ~24899). A2 не помогает.
A2-сэмплы (24900/24847/24845) кластеризованы чуть НИЖЕ control. → A2 default-off остаётся, не растим.

## ИТОГОВЫЙ ВЫВОД iter4 (objective track)
Перепробованы: B1 (random revisit), B2 (stochastic prune), A2 (arrive-bonus) — **все ноль/негатив
на rand-C вне шума (~±0.3%).** Диагностика объяснила почему:
- greedy 20156 → LNS 24818 (+23%) → portfolio-12 25027 (+0.8%): **поиск насыщен** (single-LNS почти
  выжимает объектив, portfolio добавляет крохи);
- congestion-Дейкстра (главный «лучшая метрика» рычаг, RANDOM +5.3%) **УЖЕ зашиплена** в kDefaults
  (λ6, config.hpp:1455);
- → инкрементальные search-tweaks и мелкие objective-бонусы упираются в потолок уже-оптимального
  объектива ~24900 на rand-C.
**PEPIBTX_LNS на rand-C near-ceiling для этой архитектуры.** Чтобы пробить «сильно больше» нужно ЛИБО:
1. тюнить уже-зашипленную dijkstra (apply_mode 0→1/2 STACKED+excess_lambda — единственный непротестированный
   крупный objective-рычаг, memory намекает на расширение random-выигрыша на loose-картах); ЛИБО
2. сменить тест-карту (rand-C мб насыщен; на fulfill/dense headroom может быть больше); ЛИБО
3. архитектурный рычаг (lookahead отвергнут юзером; scheduler вне scope LNS-задачи).
Рекомендация: вариант 1 (dijkstra apply_mode/excess свип) — следующий по приоритету.

## A/B 6: dijkstra_lambda свип {3,6,12} (within-run, 1 выборка) → λ=6 ОПТИМАЛЕН
`--env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=3,6,12` (env-driven, без пересборки)

| dijkstra_lambda | finished | vs λ=6 |
|---|---|---|
| 3 | 24701 | −141 (−0.57%) |
| **6 (shipped)** | **24842** | — (ПИК) |
| 12 | 24697 | −145 (−0.59%) |

**Чёткая перевёрнутая-U, пик ровно на шипленном λ=6; оба направления хуже на ~0.6%.** Главный
objective-рычаг (congestion-distance) УЖЕ ОПТИМАЛЬНО ОТТЮНЕН для rand-C — re-tuning λ headroom не даёт.

## ОКОНЧАТЕЛЬНЫЙ ВЫВОД iter4: PEPIBTX_LNS на rand-C НА ПОТОЛКЕ ДЛЯ АРХИТЕКТУРЫ
Исчерпывающе проверено: B1 (random revisit), B2 (stochastic prune), A2 (arrive-bonus), dijkstra-λ
re-tune — **всё ноль/негатив вне шума (~±0.3-0.6%).** Эмпирическая картина:
- search saturated (greedy 20156 → LNS 24818 +23% → portfolio +0.5%);
- congestion-distance (главная «лучшая метрика») УЖЕ зашиплена И оптимально оттюнена (λ=6 = пик);
- → нет лёгкого objective/search headroom на rand-C сверх уже-зашипленного flagship (~24900).
**Чтобы пробить «сильно больше» нужно решение пользователя по направлению:**
1. сменить тест-карту — rand-C мб уникально насыщен; на fulfill/dense headroom может быть больше
   (там congestion-distance давала +24%/+7% — значит карты НЕ насыщены планером);
2. принять потолок rand-C для этой архитектуры;
3. более глубокий objective-рычаг (apply_mode STACKED+excess — НЕ протестирован из-за неизвестного
   масштаба excess_lambda; вероятность мала, т.к. REPLACE λ уже оптимален) ИЛИ архитектурный
   (lookahead/warm-start отвергнуты юзером; scheduler вне scope).
**Все эксперименты — под env-флагами default-off, flagship byte-identical, закоммичены.**

## ВАЖНАЯ КОРРЕКТИРОВКА модели (код = истина): congestion-distance УЖЕ В FLAGSHIP
config.hpp:1455 kDefaults `.dijkstra_lambda = 6.0` (НЕ 0 — комментарий на 550 «0.0 (default)» лжёт;
1454 «Откат dijkstra_lambda=0» = значение для ОТКЛЮЧЕНИЯ). **Congestion-Дейкстра (REPLACE, λ6) УЖЕ
зашиплена и включена на всех картах кроме iron** (SHIP 2026-06-11; замеры в комментарии: RANDOM +5.3%
median, fulfill-B +24.4%, fulfill-A +12.8%). Воркер её считает (async_step_planner.cpp:346
recompute_dijkstra при λ>0), планер читает в get_smart_dist_IMPL:654. → Мой «control» (24813-25027)
УЖЕ congestion-aware. Congestion-distance НЕ нетронутый рычаг — он в baseline. **Остаток
objective-headroom меньше ожидаемого.** Оставшиеся objective-рычаги:
- A2 arrive-bonus (новое, ~0.5% — confirming);
- тюнинг уже-зашипленной dijkstra: apply_mode 0(REPLACE)→1(ADDITIVE_EXCESS)/2(STACKED),
  dijkstra_excess_lambda, dijkstra_lambda 6→другое, dijkstra_scale (config.hpp:582-589, env
  LORR_EPIBTX_DIJKSTRA_*). Memory [[project_partition_dhm]]: apply_mode STACKED может расширить
  random-выигрыш (base-congestion раздавлен компрессией на loose rand-B/D).
- A3 near-goal power, A4 soon-block (ещё не реализованы).

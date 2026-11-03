# EPIBTX snapshot bench — почему отрицательный скор (iter1 root cause)

Метрика стенда (`tools/epibtx_replay.cpp`, `epibtx_snapshot_bench.py`):
```
get_score() = Σ_r (smart_dist(r,0) − smart_dist(r, desired_r)) · robot_power[r]
```
— суммарный одношаговый прогресс к целям относительно «стоять на месте». Выше = лучше.

## Ключевой факт: 0 — это пол «все ждут»
Если каждый агент выбирает op 0 (WAIT), то для каждого r: `smart_dist(r,0) − smart_dist(r,0) = 0`
→ суммарный score = **ровно 0** (проверено: op 0 = WWW, путь остаётся в текущей клетке,
`update_score` в `add_path`/`remove_path` epibtx.cpp:1137-1140).

**Следствие: любой отрицательный score = планер выдал план СТРОГО ХУЖЕ, чем бездействие.**
Это и есть «планер не справляется», которое видно в данных.

Данные (`epibtx_experiments/lns_budget_sweep_p16t2/compare.txt`):
| сценарий | base EPIBTX | LNS@200 |
|---|---|---|
| fulfill-A (warehouse, 10000 аг.) | **−163557** | +416585 (+354%) |
| fulfill-B (warehouse, 5000) | +427501 | +683998 (+60%) |
| dense (maze/room/rand) | положит. | +1…+11% |

LNS@10 всюду провальный (simple_1: 44.3 → 1.6) — это **артефакт wall-clock-бюджета**:
базовый `EPIBTX::solve()` бейлит по `get_now() >= end_time` ДО построения агентов на
крошечном бюджете (replay меряет per-tick wall-clock). НЕ алгоритмический баг; достоверны
замеры ≥50 мс.

## Почему base EPIBTX уходит в минус (верифицировано по коду)
1. **`build_impl` (epibtx.cpp:1454-1795) — жадный PIBT без глобального score-гейта.** Агент
   из `order` (сорт по `robot_power` desc) берёт ПЕРВУЮ допустимую op из `robot_desires[r]`
   (сорт по `smart_dist` asc). При конфликте — push нижнеприоритетного блокера, и push
   принимается СРАЗУ (epibtx.cpp:1730 `RetType::ACCEPTED`) **без проверки, что глобальный
   score не упал** — чистый приоритет.
2. Под высокой плотностью (warehouse 10000 аг.) каскад вытеснений форсит многих
   низкоприоритетных агентов в op'ы ДАЛЬШЕ от цели → суммарный одношаговый прогресс
   net-отрицательный. Это классическое свойство PIBT (не оптимизирует глобальный objective).
3. **Multi-pass не спасает**: `build()` (epibtx.cpp:1846) делает `remove_path(r)` перед
   `build_impl` — score не накапливается между проходами (двойного счёта нет), но и не
   вытаскивает из локального минимума greedy.
4. **LNS вытаскивает**: `EPIBTX_LNS::try_build` (epibtx_lns.cpp:50-120) принимает ход только
   при `consider()` = `old_score − 1e-6 <= cur_score` (не-ухудшающий) → cur_score
   монотонно не убывает → fulfill-A −163k → +416k за 200 мс.

## Масштаб −16/агент — открытый под-вопрос (для верификации)
depth=3, на WAREHOUSE `dist_compress` RANDOM-only → `smart_dist` = сырое HM-расстояние,
`robot_power ≤ 1`. Тогда `|вклад_r| ≤ depth = 3`, но −163557/10000 ≈ −16.4/агент превышает
это ×5. Гипотезы (нужна проверка трейсом на снимке): (а) часть выбранных op имеют endpoint с
HM = `kInvalidDist` (недостижимо) → огромный `smart_dist` → большой минус; (б) компрессия
всё же применяется на warehouse; (в) `robot_power` > 1. См. `get_smart_dist_IMPL`
(epibtx.cpp:579-1107), `get_hm().get` → `kInvalidDist` для недостижимых.

## Где можно «зафлорить» (feasibility)
`init_seed_desires` (epibtx.cpp:2175): forced-агенты (in-primitive F/R/C, опц. in-delay)
резервируют ресурсы ПЕРВЫМИ (Pass 1) — их вклад фиксирован. **Free-агенты** стартуют с
op 0 (WAIT) и МОГУТ быть возвращены в WAIT, если их WAIT-клетки не заняты другим. Значит
score-floor / WAIT-revert реализуем, но только для free-агентов.

## Цель итераций
Поднять `avg_replay_score` на simple/tunel/dense/fulfill (особенно убрать минус fulfill-A)
для EPIBTX / EPIBTX_LNS / PEPIBTX_LNS2, без регрессий. Все правки — под флагом, default-off
(flagship байт-в-байт), эффекты с map-split гейтить по типу карты (не диспатч планера).

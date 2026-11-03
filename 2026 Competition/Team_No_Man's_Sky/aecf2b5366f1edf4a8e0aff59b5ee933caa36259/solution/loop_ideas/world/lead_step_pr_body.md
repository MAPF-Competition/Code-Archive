Статус: отрицательный

## Гипотеза
LEAD_STEP (`PlannerMode::LEAD_STEP`, env `LORR_STEP_LEAD_TICKS=X`) интерполирует SYNC_STEP↔STEP по
lead-time (воркер стартует за X тиков до boundary, предсказывает на X вперёд). Проверяли: даёт ли
подобранный X (+ gridlock-фикс) выигрыш над флагманом.

## Что сделано (всё default-off / reversible, флагман байт-в-байт)
- **#4** `budget_ticks = min(lead+1, boundary_period)` → LEAD X=action_cost теперь **байт-в-байт STEP**.
- **#2** collision-finalizer (`LORR_PREDICT_COLLISION_FINALIZE`, default-off) — гарантирует overlap-free
  predicted state; **НЕ лечит gridlock** (проверено: X=7 ON=0), оставлен как валидный overlap-инструмент.
- lead-clamp `step_lead_ticks`: комментарий + one-time DEBUG-варнинг при `X>action_cost` (≡ STEP).
- World: `World::predict(X)` + правка врущих комментариев (`build_robots_from_world`→`fill_robots_from_roll`).

## ⚠️ Критическая методологическая ошибка (найдена и исправлена в конце сессии)
Бóльшая часть сессии сравнивала LEAD против baseline, полученного форсом `--env-sweep LORR_PLANNER_MODE=SYNC_STEP`.
Это **НЕВЕРНО**: флагман применяет ПЕР-МАП тюнинг через TestConfigOverride-таблицу (`config.hpp:2677/3260`)
— STEP на rand/fulfill/orz/iron, SYNC на малых. Форс `LORR_PLANNER_MODE` глобально ЗАТИРАЕТ этот тюнинг,
давая деградированный «SYNC-baseline». Дельты против него **раздуты в пользу LEAD и невалидны**.

## Результат (КОРРЕКТНЫЙ baseline — pure-flagship)
| карта | pure-flagship | LEAD X=1+DIV5 | Δ |
|---|--:|--:|--:|
| rand ALL (LNS, 10k, p16×t1) | **79673** (mode=STEP) | 57549 | **−28%** |
| rand-A | 19851 (STEP) | 13412 | −32% |
| dense simple/tunnel (flagship=SYNC, дельты валидны) | — | — | −16% / −11% |

## Вывод: NEGATIVE (dominated)
**LEAD_STEP проигрывает флагману ВЕЗДЕ и это фундаментально:** флагман уже выбирает ОПТИМАЛЬНЫЙ endpoint
пер-мап (STEP где forward-prediction помогает, SYNC где вредит). LEAD = интерполяция между SYNC и STEP →
по определению суб-оптимальна относительно лучшего из двух концов. Никакой X не бьёт per-map-optimal.

## Выводы (что вычёркиваем / чему научились)
1. **LEAD/lead-time направление ЗАКРЫТО** — доминируется per-map mode-selection флагмана.
2. **МЕТОДИКА: НИКОГДА не форсить `LORR_PLANNER_MODE`/mode-параметры глобально** при сравнении с флагманом —
   затирает TestConfigOverride. Сравнивать LEAD/новый-режим-everywhere vs pure-flagship (без mode-override).
3. **EPIBTX ≠ прокси для LNS** при бюджет-чувствительных изменениях (non-anytime vs anytime): EPIBTX-«gain»
   на fulfill был артефактом, на LNS не перенёсся.
4. **gridlock LEAD = плотность агентов** (не X=7): forward-prediction ломается на плотном трафике; чинится
   `LORR_STEP_SYNC_RESOLVE_DIV` (fallback в SYNC), но это лишь возвращает к SYNC — выигрыша нет.

Детали: `solution/readme/planners/results.md` (секция 2026-07-17) + `baselines_modes_depth.md`.

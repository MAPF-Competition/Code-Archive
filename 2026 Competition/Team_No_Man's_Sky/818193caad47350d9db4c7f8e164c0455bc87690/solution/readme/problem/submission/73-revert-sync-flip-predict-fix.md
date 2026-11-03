[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #73 — `7cb734f7` «revert SYNC-flip → флагман STEP + predict-fix −3 (planning-45)» — **265472 / 9.295, +0.005 vs #71; predict-fix: iron/bos ↑, fulfill-A/B ↓**

- **Коммит:** `7cb734f7` (2026-07-13, merge PR #37 `planning-45/revert-sync-flip`). Откат #72-flip
  (`580c9fa9`): все карты возвращены к флагманским режимам на #71 EPIBTX-plain-базе — крупные
  (fulfill-A/B/C, orz, iron, bos, rand) STEP, малые (maze-A/B, room-A/B) SYNC_STEP, rand STEP+d4;
  throttle/spread per-map сохранены. Поверх #71 добавились ДВА новых дефолта:
  1. **`predict_delay_prefix` −1→−3** (`fc274dfc`, planning-44, `LORR_PREDICT_DELAY_PREFIX`):
     data-driven позиция delayed-агента в STEP-предикте (remaining = E[total] − delay_age вместо
     freeze всего интервала). Ставка [SHIP fulfill-C]: локально −8.8% на C-4, но local ≠ eval (#72).
  2. **reassign switch-margin=5 на WAREHOUSE** (`65afeb90`, задача 47, anti-thrash): гейт
     `get_map_type()==WAREHOUSE` → только fulfill-A/B/C; локальный A/B давал fulfill-A +3.5%.
- **Total: 265472 / 9.295** (exact-sum 9.295) — **+1706 tasks / +0.005 vs #71** (263766 / 9.290).
  НЕ флагман (#68 9.954), rank 6 среди наших. **Лидерборд СТАБИЛЕН** (implied max всех 11 карт =
  текущие пины) → **0 LH, max не двигает**; source current_max = #73 (свежий датапойнт).

## Результаты по картам (vs база #71; обе EPIBTX plain — менялись predict-fix + switch-margin)

| Map | #71 | #73 | Δ | что действовало | вердикт |
|---|---:|---:|---:|---|---|
| iron | 123184 | **126999** | **+3.1%** | predict-fix | 🟢 на границе 1-run шума, но крупнейший плюс |
| bos | 13507 | **13828** | **+2.4%** | predict-fix | 🟢 вероятный плюс |
| rand-A | 14601 | 14700 | +0.7% | predict-fix | шум |
| orz | 19055 | **19171** | +0.6% | predict-fix | шум; **наш 2-й orz-результат** (после LH #56 20899) |
| fulfill-C | 9678 | 9735 | **+0.6%** | predict + margin | 🔴 **цель predict-fix — В ШУМЕ, ставка не сыграла** |
| fulfill-A | 21713 | 20989 | **−3.3%** | predict + margin | 🔴 регресс |
| fulfill-B | 59860 | 57882 | **−3.3%** | predict + margin | 🔴 регресс (согласован с A — похоже, реальный) |
| maze-A / maze-B | 185 / 230 | 185 / 230 | 0 | байт-в-байт #71 | идентичны |
| room-A / room-B | 868 / 885 | 868 / 885 | 0 | байт-в-байт #71 | идентичны |
| **Total** | 263766 | **265472** | **+0.65%** | | +0.005 score |

`[Invalid Actions]` по всем картам (как #71), `[Invalid Schedules]` на orz. maze/room None.

## Разбор

- **Малые SYNC-карты вернули ЧИСЛО-В-ЧИСЛО #71** (185/230/868/885): predict-fix действует только в
  STEP-предикте, switch-margin — только на WAREHOUSE → конфиг малых байт-в-байт #71, и eval выдал
  идентичные tasks. Полезный факт: **eval детерминирован при идентичном бинаре+конфиге** (на этих картах).
- **Не-warehouse STEP-карты — чистый A/B predict-fix, все в плюс:** iron +3.1%, bos +2.4%, orz/rand
  +0.6–0.7%. Паттерн согласованный (4 из 4 вверх) — predict-fix на разреженных крупных картах
  выглядит реальным плюсом, хотя поодиночке в пределах шума 1–3%.
- **Warehouse — конфаунд:** на fulfill-A/B/C predict-fix и switch-margin применились ВМЕСТЕ,
  вклад не разделить. Оба fulfill-A/B −3.3% (согласованно → вероятно реально); локальный
  switch-margin +3.5% (1-run, на границе шума) НЕ перенёсся. Кандидаты-виновники: margin душит
  полезные reassign'ы на плотном warehouse ЛИБО predict −3 хуже freeze −1 в плотном потоке
  (сосед двигается раньше предсказанного → конфликт-каскад). **Разделение — следующий A/B:**
  сабмит с `reassign_switch_margin_pct_warehouse=0` (или `LORR_PREDICT_DELAY_PREFIX=-1) в kDefaults.
- **fulfill-C 9735 (+0.6%) — ставка [SHIP fulfill-C] НЕ сыграла:** predict-fix не лечит eval-C.
  Главный ход на C остаётся из [#72](72-flip-sync-step.md): **per-map SYNC-override только на
  fulfill-C** (там же прикидка +0.06 total; [задача 51](../todo/51_fulfill_c_delay_robustness.md)).

## Вердикт
🟡 **Микро-плюс как сабмит** (+0.005 vs #71; всё ещё −0.66 к флагману #68 — EPIBTX-plain-база
дешевле GoalRows-LNS-флагмана). ✅ predict-fix −3 подтверждён безвредным-до-полезного на
разреженных STEP-картах (iron/bos). 🔴 На warehouse пара (predict, margin=5) дала −3.3% — нужно
разделение A/B, до тех пор для флагман-сабмитов margin-дефолт под вопросом. 🔴 fulfill-C
predict-ставка не сыграла → C-рычаг по-прежнему SYNC-override (#72). Флагман для сабмита — **#68**.

**Пересборка / откат:** predict-fix → `LORR_PREDICT_DELAY_PREFIX=-1` (byte-identical прежнему);
switch-margin → `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT_WAREHOUSE=0`; режимы карт = флагман (#71-набор).

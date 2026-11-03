[← Журнал сабмитов](../submission.md)

# #77 — `d71d3a85` «program-GG per-fulfill (A=v2/B=v9/C=v2) + F-в-стену + AgentPriority/continuous ON» — 🚨 РЕГРЕСС 293950 / 9.886 (−0.284 vs #75 10.170); НО 🏆🏆 2 NEW LH: fulfill-B 73244-рекорд + maze-A 206 (забрали у конкурента)

> ℹ **Нумерация.** На origin/main этот сабмит был задокументирован как «#76» (файл `76-program-gg-per-fulfill.md`, docs-коммит `dd9c28c`) — параллельно с этой веткой, где #76 = `2df09cd` ([76-fulfill-a-collapse.md](76-fulfill-a-collapse.md), 9.546). Хронология по implied-max однозначная: `2df09cd` отскорен против max ДО рекордов `d71d3a85` (fulfill-B 72729, maze-A 198), поэтому порядок: **#76 `2df09cd` → #77 `d71d3a85` → #78 `8d074a72`**.

**Коммит:** `d71d3a85` (HEAD main, 2026-07-15). = #75 + два program-GG коммита (`0e0f3a5b` program-GG + `d71d3a85` fulfill-C=v2) + унаследованные пост-#75 default-on, которых НЕ было в eval-#75.

## Конфиг = #75 + GG-правки + унаследованные globals

**GG-правки (`0e0f3a5b`, `d71d3a85`):**
- warehouse GG строится ТОЛЬКО программно (удалены файловые `warehouse_long_corridor_large*.txt`).
- per-fulfill: **A=v2, B=v9** (дефолты структуры = бывший файловый GG), **C=v2** (как A; flowlane → env-опция).
- `set_walls`: FORWARD в стену/за край → BLOCKED.
- откат dev-негативных ставок: fulfill-A tflow λ4, room-B tflow λ2.

**Унаследовано с main пост-#75 (НЕ в eval-#75, впервые на eval):**
- **AgentPriority** (`85ef6e5f`, default-on) — поведенческая замена rank-power на distance-score в планере, ВСЕ карты.
- **continuous scheduler** (`18453548`, default-on) — per-tick пересчёт worker'а.
- cross-map congestion: room-A λ2, bos λ1, maze-A/B λ1.

## Результат: Total 293950 / 9.886 — 🚨 РЕГРЕСС −0.284 vs #75

| Карта | #75 | #77 | Δ | Score | Итог |
|---|---|---|---|---|---|
| bos | 14870 | 14781 | −0.6% | 0.988 | шум |
| **fulfill-A** | 27314 | 25481 | **−6.7%** | 0.933 | 🚨 регресс (globals) |
| **fulfill-B** | 65093 | **73244** | **+12.5%** | 1.000 🏆 | 🎯 v9 сыграл — NEW LH-рекорд (>#48 72729) |
| **fulfill-C** | 11829 | **8465** | **−28.4%** | 0.381 | 🚨 тот же v2-GG+SYNC → виноваты ТОЛЬКО globals |
| iron | 131908 | 131764 | −0.1% | 0.995 | держит |
| **maze-A** | 192 | **206** | **+7.3%** | 1.000 🏆 | 🚀 забрали LH у конкурента (198); λ1 перенёсся |
| maze-B | 243 | 245 | +0.8% | 0.957 | + |
| **orz** | 19949 | 18408 | **−7.7%** | 0.881 | 🚨 регресс (globals / orz-шум ±10%) |
| rand-A | 19905 | 19588 | −1.6% | 0.978 | шум |
| **room-A** | 981 | 865 | **−11.8%** | 0.882 | 🚨 λ2 НЕ перенёсся (dev +9.8%) / globals |
| room-B | 896 | 903 | +0.8% | 0.891 | шум |
| **Total** | (10.170) | **293950** | +tasks | **9.886** | **−0.284** |

**LH (raised max this run) = 2:** fulfill-B 73244, maze-A 206. Warnings: [Invalid Actions] почти везде, [Invalid Schedules] на orz/room-B.

## Разбор

- 🎯 **fulfill-B v9 ВАЛИДИРОВАН НА EVAL: 65093 → 73244 (+12.5%), score 0.895 → 1.000 — NEW LH-рекорд** (побил наш же #48 72729). Программный v9 (дефолты `WarehouseZoneWeights`) численно воспроизвёл/превзошёл бывший файловый GG. Главный рычаг сессии сыграл ровно как предсказано (+0.10).
- 🏆 **maze-A 192 → 206 — забрали LH у конкурента (198).** congestion λ1 (dev +5%) перенёсся на eval. +0.030.
- 🚨 **fulfill-C −28.4% (11829 → 8465) — САМЫЙ ГРОМКИЙ регресс.** Конфиг fulfill-C **идентичен** #75 (v2-GG + SYNC_STEP; C=v2 = байт-в-байт A). Единственное отличие — **AgentPriority + continuous scheduler**. Прямая атрибуция: **globals обвалили C на 28%.**
- 🚨 **fulfill-A −6.7% (25481).** GG = v2 без λ4 = базовый #75-конфиг. Отличие — только globals → **globals срезали и A** (потеряли забанченную 1.0 → 0.933).
- 🚨 **orz −7.7% (18408), room-A −11.8% (865).** orz-конфиг = #75 (SYNC+throttle+spread) → globals или orz-шум ±10%. room-A: добавлены λ2 **и** globals — dev-λ2 +9.8% на eval НЕ подтвердился (−11.8%).
- Итог по знаку: **2 выигрыша (fulfill-B +0.105, maze-A +0.030 = +0.135) перебиты 4 регрессами (fulfill-C −0.151, room-A −0.118, orz −0.074, fulfill-A −0.067 = −0.41).** Нетто −0.284.

## Вердикт

**🚨 РЕГРЕСС как флагман (9.886 < #75 10.170), НО ценнейший сигнал + 2 NEW LH.** Развязка гипотез:
- ✅ **fulfill-B v9 = KEEP** (доказанный +0.105, LH-рекорд) — оставляем.
- ✅ **maze-A λ1 = KEEP** (перенёсся, забрали LH).
- 🔴 **AgentPriority + continuous scheduler = REVERT** — оба default-on, впервые на eval, **net-токсичны**: срезали fulfill-A/C + orz (fulfill-C −28% при идентичном GG — чистая атрибуция). Ровно риск, помеченный до сабмита.
- 🟠 **room-A λ2 = suspect** (dev +9.8% → eval −11.8%; не разделить с globals — нужен A/B без globals).

**Следующий сабмит = #77 − AgentPriority − continuous scheduler (± room-A λ2):** прогноз возврат fulfill-A/C/orz к #75-уровню + сохранение fulfill-B v9 (+0.105) и maze-A (+0.030) → **~10.30.** current_max ↑ fulfill-B 73244 / maze-A 206. (Фактический следующий — [#78](78-predict-advance-freeze-delayed.md) — этот план НЕ выполнил: валидировал predictor-ось, globals остались ON.)

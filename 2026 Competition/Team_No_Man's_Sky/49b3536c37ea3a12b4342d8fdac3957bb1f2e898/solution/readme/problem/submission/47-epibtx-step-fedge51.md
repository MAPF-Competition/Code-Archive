[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #47 — `82438a1` «EPIBTX чистый STEP + f_edge_mask=51 (резервационная модель)» — **3-е (9.177); iron NEW рекорд 81835; уровень plain-EPIBTX (< LNS)**

- **Конфиг:** plain EPIBTX в чистом STEP-режиме (SYNC_STEP per-map гейт `LORR_STEP_SYNC_MAP_GATE` default-off → STEP на всех картах) + **F-резервационная маска `f_edge_mask`=51** (A→B + swap + перп-выезд из B; запекается в `Graph::forward_edges`; убрана перп-пара ВЪЕЗДА в A vs модели «все 6» mask 63). Рейнейм `forward_edges6`→`forward_edges` (массив 6 слотов, маскированные=0). swap критичен (без него −95% — head-on дедлоки). Локально: **+12-13% малые / +1-3% fulfill** vs mask 63.
- **Total: 9.177 (3-е) — уровень plain-EPIBTX** (≈#45 9.176, #43 9.165, #40 9.093), НИЖЕ LNS-флагмана (#41 9.454 / #44 9.402). **На eval по combined total f_edge_mask=51 ≈ прошлый plain-EPIBTX (в пределах шума).**
- **🏆 iron NEW рекорд LH 81835** (побил #43 81538 — наш максимум). **orz 10501** (наш 2-й после #25 LH 12015; скачок с #46 8476 / #43 7539). **rand-A 14008** (близко к #39 LH 14593, высоко для plain). → **f_edge_mask=51 реально помог orz/rand-A/iron** (меньше перерезервирования).
- **vs старые EPIBTX-STEP:** #31 (EPIBTX(3) STEP) = 6.424, #34 (EPIBTX STEP +BG) = 7.234 (актуализ.) → #47 (9.177) +2.0..+2.75 — но это накопленный эффект dijkstra/connectivity/iron-прорыва + маски, не изоляция f_edge_mask.
- **bos:** конкурент рванул СНОВА 11248→≈12247 (#47 bos=7949/0.649) — bos-скоры всех −0.07.
- **⚠ Warnings:** `[Invalid Schedules]` iron/orz; `[Invalid Actions]` 9/11 (чисто maze-A/B).
- **Verdict:** **f_edge_mask=51 — держать** (нейтрально-плюс по total, + iron-рекорд + orz/rand-A). Plain EPIBTX (даже с маской) < LNS → флагман #41/#44. **Кандидат: f_edge_mask=51 поверх LNS.** **POTENTIAL = 10.331.**

## Сводка «что принёс»

Что принёс #47 (EPIBTX чистый STEP + f_edge_mask=51 — новая F-резервационная модель):
- **Конфиг:** plain EPIBTX в чистом STEP-режиме (SYNC_STEP per-map гейт `LORR_STEP_SYNC_MAP_GATE` default-off) + F-резервационная маска **f_edge_mask=51** (A→B + swap + перп-выезд из B; убрана перп-пара ВЪЕЗДА в A vs модели «все 6 рёбер» mask 63). swap критичен (без него −95%, head-on дедлоки). Локально: +12-13% малые карты / +1-3% fulfill vs mask 63.
- **Total: 9.177 (3-е место) — уровень plain-EPIBTX** (≈#45 9.176, #43 9.165, #40 9.093), НИЖЕ LNS-флагмана (#41 9.454 / #44 9.402). По total на eval f_edge_mask=51 ≈ прошлый plain-EPIBTX (в пределах шума), НО:
- **🏆 iron NEW рекорд LH 81835** (побил #43 81538 — наш максимум iron). **orz 10501** — наш 2-й после #25 (12015), скачок с #46 8476 / #43 7539. **rand-A 14008** — близко к #39 LH 14593, высоко для plain. Это указывает: **f_edge_mask=51 реально помог orz/rand-A/iron** (меньше перерезервирования → больше пропускной).
- **Сравнение со старыми EPIBTX-STEP:** #31 (EPIBTX(3) STEP) = 6.424, #34 (EPIBTX STEP +BG) = 7.234 актуализ. → #47 (9.177) ОГРОМНО выше (+2.0..+2.75), но это накопленный эффект ВСЕГО с тех пор (dijkstra HM, connectivity-fix, iron-прорыв, f_edge_mask), не изоляция маски.
- **⚠** `[Invalid Schedules]` iron/orz; `[Invalid Actions]` 9/11 (чисто maze-A/B).
- **Вывод: f_edge_mask=51 — нейтрально-плюс по combined total vs прошлого plain-EPIBTX, но даёт iron-рекорд + заметный рост orz/rand-A; держать. Plain EPIBTX (даже с маской) остаётся ниже LNS — флагман #41/#44.** Кандидат: f_edge_mask=51 поверх LNS.

---
**Пересборка:** `git checkout 82438a1 -- solution/src/ && ./compile.sh`

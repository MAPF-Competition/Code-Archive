[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #49 — `afa6538` «Merge planning-9: lazy OperationsMap (iron OOM fix, depth=4, flagship EPIBTX_LNS)» — **РЕГРЕСС (8.115, 12-е); iron OOM-фикс НЕ сработал (iron=0); rand-A NEW LH 18427**

- **Конфиг:** flagship EPIBTX_LNS **depth=4** (был 3) + **ленивый OperationsMap** — мерж planning-9, заявлен как фикс iron OOM (карта 10k агентов / 1.8M клеток падала по памяти; идея — не материализовать всю OperationsMap, строить лениво).
- **🚨 iron OOM-фикс НЕ СРАБОТАЛ: iron = 0** (warnings `None`, не Invalid Actions → нулевой результат = краш/OOM/не отработал). **Total 133923 / 8.115 — РЕГРЕСС** vs #48 9.258 (iron=0 ≈ −0.85 от total). **12-е место, НЕ флагман.**
- **🏆 rand-A NEW LH 18427** — единственный плюс: побил наш #48 17240 (+6.9%; rand-A LH #48→#49). depth=4 LNS реально помог random-open. **★ NEW best maze-A 191** (побил #48 189).
- **Наш #49 поднял rand-A-max** 17240→18427 → актуализировал флагмана #48 9.258→9.184 (и room-B-max вырос 953→963 — это уже конкурент). iron-max остаётся ≈90815 (конкурент; #49 iron=0 не двигает).
- **Профиль vs #48 (без iron):** fulfill-A 22530→21488, fulfill-B 72729→69401, fulfill-C 8353→8039, orz 7910→7105, room-A 905→829, room-B 909→864 — почти везде чуть ниже (depth=4 медленнее на дефолтном budget); bos/maze-A/rand-A выше.
- **⚠ Warnings:** `[Invalid Actions]` 8/11; `None` на iron (=0, краш)/maze-A/room-B; `[Invalid Schedules]` orz.
- **Verdict:** **lazy-OperationsMap iron OOM-фикс на eval НЕ сработал (iron всё ещё 0) — #49 диагностический/откатной.** Флагман для сабмита — #48 (9.184). depth=4 даёт rand-A-рекорд, но по картам ≈/чуть хуже depth=3 на дефолтном budget. **iron остаётся нерешённым** (нужен рабочий OOM-фикс или plain-режим под лимит RAM/времени). **POTENTIAL = 10.260.**

## Сводка «что принёс»

Что принёс #49 (Merge planning-9: lazy OperationsMap, depth=4 — РЕГРЕСС, iron OOM-фикс не сработал):
- **Конфиг:** flagship EPIBTX_LNS depth=4 (был 3) + **ленивый OperationsMap** — заявлен как фикс iron OOM (карта 10k агентов / 1.8M клеток падала по памяти). Идея: не материализовать всю OperationsMap, а строить лениво.
- **🚨 iron OOM-фикс НЕ СРАБОТАЛ: iron = 0** (warnings `None` — не Invalid Actions, а нулевой результат → краш/OOM/не отработал на eval). **Total 133923 / 8.115 — РЕГРЕСС** vs #48 9.258 (iron=0 стоит ~0.85 от total). **#49 — 12-е место, НЕ флагман.**
- **🏆 rand-A NEW LH 18427** — единственный плюс: побил наш же #48 17240 (+6.9%); rand-A LH #48→#49. depth=4 LNS реально помог random-open. Также maze-A 191 — наш новый ★ best (побил #48 189).
- **Цена для остальных (наш же #49 поднял max'ы):** rand-A-max 17240→18427 → rand-A-скоры всех наших −; room-B-max вырос 953→≈963 (это уже конкурент, не мы). Это актуализировало флагмана #48 9.258→9.184.
- **Профиль (vs #48, без iron):** fulfill-A 22530→21488, fulfill-B 72729→69401, fulfill-C 8353→8039, orz 7910→7105, room-A 905→829, room-B 909→864 — почти везде чуть ниже #48 (depth=4 медленнее на дефолтном budget). bos 7279→7367, maze-A 189→191, rand-A 17240→18427 — выше.
- **⚠ Warnings:** `[Invalid Actions]` 8/11; `None` на iron (=0, краш)/maze-A/room-B; `[Invalid Schedules]` orz.
- **Вывод: lazy-OperationsMap iron OOM-фикс на eval не сработал (iron всё ещё 0) — #49 откатной/диагностический.** Для сабмита держим #48 (9.184). depth=4 даёт rand-A-рекорд, но в целом по картам ≈ или чуть хуже depth=3 на дефолтном budget. **iron остаётся нерешённым (нужен рабочий OOM-фикс ИЛИ plain-режим под лимит памяти/времени).** **POTENTIAL = 10.260.**

---
**Пересборка:** `git checkout afa6538 -- solution/src/ && ./compile.sh`

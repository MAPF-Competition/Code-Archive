[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #51 — `2c2807c` «config: planner EPIBTX (depth 3), TOPK_HUNGARIAN source_weight 5→1» — **РЕГРЕССИЯ 8.734 (9/50); plain EPIBTX vs LNS-флагман #50; 0 ★/LH**

- **Конфиг:** ровно конфиг #50 (`31e4395`, ancestor), но **planner.type EPIBTX_LNS → EPIBTX** (plain, без LNS destroy/repair), depth=3, + **TOPK_HUNGARIAN_GREEDY source_weight 5→1**. Единственный код-diff vs #50 — эти 2 строки в `config.hpp`; override «все малые карты → SYNC, крупные → STEP» унаследован без изменений.
- **🚨 РЕГРЕССИЯ: Total 198606 / 8.734** (eval-отчёт 8.735 = sum округлённых ячеек; наш exact-sum 8.734 — fulfill-A pin 23155 → 0.904 vs eval 0.905). Ранг **9/50**, между #40 (8.803) и #37 (8.699). НЕ флагман.
- **Plain без LNS просаживает warehouse/rand-A (vs #50, override тот же):** fulfill-B 72698→56486 (**−22%**), fulfill-A 22916→20939, rand-A 18157→11263 (**−38%** — sw=1 + нет LNS); малые тоже ниже хоть SYNC сохранён (теряется LNS-выигрыш): maze-A 194→180, maze-B 237→216, room-A 924→857, room-B 916→855.
- **Где plain выше #50:** iron 77498→80366, orz 7928→10173, fulfill-C 8191→9209, bos 7283→8062 (plain быстрее под лимитом). Но суммарно LNS-плюсы warehouse/rand-A перевешивают → −0.63 к total.
- **0 NEW ★/LH** — каждая карта < нашего же record (iron 80366 < #47 81835; fulfill-B 56486 ≪ #48 72729; rand-A 11263 ≪ #49 18427).
- **🚨 конкурент вырос:** iron 91389→≈91429, fulfill-C 17438→≈17441 — просадило старые сабы на ~0.001 (флагман #50 9.363→9.362).
- **⚠ Warnings:** `[Invalid Actions]` 10/11; `None` только maze-A; `[Invalid Schedules]` fulfill-A/iron/orz.
- **Verdict:** **plain EPIBTX (+ source_weight=1) — регресс vs LNS-флагман #50** (LNS-выигрыши warehouse/rand-A > плюсы plain на iron/orz/bos; source_weight=1 дополнительно ударил по rand-A). Диагностический откат, для сабмита остаётся #50. **POTENTIAL = 10.280.**

## Сводка «что принёс»

Что принёс #51 (planner EPIBTX_LNS → EPIBTX plain (non-LNS) + source_weight 5→1 — диагностический откат, РЕГРЕССИЯ):
- **Конфиг:** ровно конфиг флагмана #50 (`31e4395` — ancestor), но **planner.type EPIBTX_LNS → EPIBTX** (plain, без LNS destroy/repair), depth=3, и TOPK_HUNGARIAN_GREEDY **`source_weight 5→1`** (вес источника в венгерском назначении задач). Единственный код-diff vs #50 — эти 2 строки в `config.hpp`; override «все малые карты → SYNC, крупные → STEP» унаследован без изменений. Коммит `2c2807c`.
- **РЕГРЕССИЯ: Total 198606 / 8.734** (eval-отчёт 8.735 = sum округлённых ячеек; наш exact-sum 8.734 — fulfill-A pin 23155 → 0.904 vs eval 0.905). Ранг **9/50**, между #40 (8.803) и #37 (8.699). НЕ флагман.
- **Plain EPIBTX без LNS просаживает warehouse и rand-A (vs #50, override тот же):** fulfill-B 72698→56486 (**−22%**), fulfill-A 22916→20939, rand-A 18157→11263 (**−38%** — source_weight=1 + нет LNS), малые карты тоже ниже хоть SYNC сохранён (LNS-выигрыш теряется): maze-A 194→180, maze-B 237→216, room-A 924→857, room-B 916→855.
- **Где plain выше #50:** iron 77498→80366 (plain быстрее на 10K-агентной карте под лимитом), orz 7928→10173, fulfill-C 8191→9209, bos 7283→8062. Но суммарно LNS-выигрыши warehouse/rand-A перевешивают → −0.63 к total.
- **Изоляция source_weight=1 — сравнение с #47 (`82438a1`, последняя plain EPIBTX(3) sw=5, тот же f_edge_mask=51):** Δ tasks #47→#51 — выше: bos +1.4% (7949→8062), fulfill-A +1.6% (20601→20939); ниже: iron −1.8% (81835→80366), fulfill-C −2.9% (9482→9209), orz −3.1% (10501→10173), fulfill-B −4.1% (58877→56486), **rand-A −19.6%** (14008→11263); total −3.3% (205278→198606). maze-B +11.3% / room-A +8.2% — это SYNC-override малых карт (унаследован от #50), НЕ sw. **rand-A −20% — главный сигнал sw=1:** SYNC на rand должен давать +2.1% (чистый A/B #50 для EPIBTX), но rand-A рухнул на 20% → подозреваем именно `source_weight=1` (параллель с #26: greedy w=1 → регресс). ⚠ **НЕ чистая изоляция** — между #47 и #51 ~70 файлов `solution/src` (через #48/#49/#50); единственная пара с минимальным diff — #51 vs #50 (2 строки: type + sw, но там сразу LNS→plain + sw). Для чистого эффекта source_weight нужен локальный A/B одного бинаря (#51 sw=1 vs sw=5) на rand/warehouse через `run_remote.sh`.
- **0 NEW ★/LH** — каждая карта < нашего же record (iron 80366 < #47 81835; fulfill-B 56486 ≪ #48 72729; rand-A 11263 ≪ #49 18427).
- **🚨 конкурент вырос:** iron 91389→≈91429 (#51 80366/0.879), fulfill-C 17438→≈17441 (#51 9209/0.528) — просадило старые сабы на ~0.001 (флагман #50 9.363→9.362).
- **⚠ Warnings:** `[Invalid Actions]` 10/11; `None` только maze-A; `[Invalid Schedules]` fulfill-A/iron/orz.
- **Вывод: plain EPIBTX (+ source_weight=1) — регресс vs LNS-флагман #50** (LNS-выигрыши warehouse/rand-A > плюсы plain на iron/orz/bos; source_weight=1 дополнительно ударил по rand-A). Диагностический откат, для сабмита остаётся #50.

---
**Пересборка:** `git checkout 2c2807c -- solution/src/ && ./compile.sh`

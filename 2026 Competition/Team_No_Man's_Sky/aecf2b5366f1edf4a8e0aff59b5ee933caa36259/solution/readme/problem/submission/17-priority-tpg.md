[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #17 — `cd0ba88` «PRIORITY_TPG» — **🏆 LH rand-A + ★ best fulfill-B, но total регресс −0.256 vs #14**

- **Total score:** **6.108** (−0.256 к #14=6.364, 7-е место среди наших).
- **Total tasks:** **71845** — **новый абсолютный максимум** среди наших (+1515 к прежнему лидеру #8 TFOG = 70330).
- **🏆 Line Honour на rand-A:** 8316 tasks (max лидерборда = 8316 = мы лидер). **Вторая LH в нашей истории** после #12 на room-B. На rand-A конкурент = 7256 (мы +14.6%).
- **★ best среди наших на fulfill-B:** 24868 / 0.517 — обогнали прошлого ★-лидера #3 = 22032/0.473 на +13%; обогнали и конкурента 22710 на +9.5%.
- **Также источник свежих current_max_global** для всей таблицы — score'ы старых сабмитов пересчитаны с этой посылки. Главные сдвиги max_global vs прошлого источника (S-track competitor 2026-05-06): **fulfill-B +1564** (46537 → 48101), **rand-A +307** (8009 → 8316 — мы новые лидеры), **bos/fulfill-A/iron/orz** — сдвиги в шуме (≤30 в абсолюте). На maze/room/fulfill-C max не изменился.
- **Конфиг (NOT pure S-track — модифицирован executor + scheduler):**
  - `planner.type = PlannerType::DEFAULT`
  - `scheduler.type` — какая-то новая стратегия (нужно уточнить в коде по sha `cd0ba88`)
  - **`executor.type = PRIORITY_TPG` (новый тип)** — модификация TPG-ordering, отсюда и название сабмита
  - `guidance.type = GraphGuidanceType::DISABLE`
- **⚠ Warning `[Invalid Actions]` на 10 из 11 карт** (все кроме maze-A) — серьёзный признак того, что executor или планер генерирует недопустимые действия. Это не дисквалифицирует сабмит, но может означать, что часть tasks недозасчиталась (агенты, делающие invalid actions, теряют tick). На maze-A нет warning — там и единственная карта где #17 не побил ни одной из наших исторических версий, но и работал без багов.
- **По картам vs #16 (PARALLEL_LNS):**

  | Карта     | #16 tasks | #17 tasks | Δ tasks | #16 score | #17 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7624 |      5880 |  −1744  |     0.880 |     0.679 |  **−0.201** ⚠ | catastrophic regress на bos |
  | fulfill-A |      9169 |      7614 |  −1555  |     0.493 |     0.409 |  **−0.084** | warehouse-A regress |
  | fulfill-B |     18456 |     24868 |  +6412  |     0.384 |     0.517 |  **+0.133** ★ | huge win — ★ best наш |
  | fulfill-C |      4703 |      7367 |  +2664  |     0.331 |     0.519 |  **+0.188** | huge win |
  | iron      |     11042 |     15091 |  +4049  |     0.192 |     0.262 |  **+0.070** | recovered iron (но ниже #15=17697) |
  | maze-A    |       115 |        99 |    −16  |     0.622 |     0.535 |  −0.087 | regress на closed N=50 |
  | maze-B    |       128 |       126 |     −2  |     0.564 |     0.555 |  −0.009 | в шуме |
  | orz       |      3208 |      1588 |  −1620  |     0.418 |     0.207 |  **−0.211** ⚠ | catastrophic — closed/narrow |
  | rand-A    |      6495 |      8316 |  +1821  |     0.781 |     1.000 🏆 |  **+0.219** ★ | **LH 🏆** |
  | room-A    |       346 |       399 |    +53  |     0.642 |     0.740 |  **+0.098** |
  | room-B    |       452 |       497 |    +45  |     0.623 |     0.685 |  **+0.062** |
  | **Total** | **61738** | **71845** | **+10107** | **5.929** | **6.108** | **+0.179** |

- **Семантика результата (split-personality):**
  - **PRIORITY_TPG резко выигрывает на open-картах с большим N** (rand-A +14.6% LH, fulfill-B +35%, fulfill-C +57%, iron +37% recovery). Видимо, новая TPG-ordering логика снижает заторы на больших открытых сетях.
  - **PRIORITY_TPG катастрофически проигрывает на closed/narrow картах** (orz −51%, bos −23%, maze-A −14%, fulfill-A −17%). Гипотеза: priority-based ordering ломает критичные dependencies в узких коридорах — агенты с высоким priority могут блокировать low-priority до deadlock.
  - **`[Invalid Actions]` warning** на 10 картах — суровый сигнал, что что-то нечисто. Это может быть как "bug, который дисквалифицирует часть actions" (тогда реальный потенциал PRIORITY_TPG выше), так и "edge case, который проигнорирован сервером" (тогда мы видим истинные числа).
  - **Net Δ vs #16 = +0.179 total**, но это не из-за того что PRIORITY_TPG лучше #16, а из-за того что **#16 был сам по себе плохой** (он -0.435 от #14). Vs flagship #14: −0.256.
- **Vs flagship #14 TOPK_HUN:**
  - #17 лучше: **rand-A +0.180** (LH!), **fulfill-B +0.069**, **fulfill-C +0.192**, **room-A +0.156**, **room-B +0.044** (5 wins).
  - #17 хуже: **orz −0.161**, **bos −0.198**, **fulfill-A −0.041**, **iron −0.036**, **maze-A −0.206**, **maze-B −0.154** (6 losses).
  - Net = +0.241 + (−0.796) = **−0.256** total.
- **Verdict:** PRIORITY_TPG — **specialist на open + large-N карты**, но валит на closed/narrow и медленные сценарии. Не вытесняет TOPK_HUN как flagship. Перспектива: либо **fix TPG-ordering для closed-карт** (priority с congestion-awareness), либо **dispatch по типу карты** (open/warehouse → PRIORITY_TPG, closed → TOPK_HUN — но это запрещено user'ом). Альтернатива: **разобраться с `[Invalid Actions]`** — если их fix даст +tasks на orz/bos, картина может измениться.

---
**Пересборка:** `git checkout cd0ba88 -- solution/src/ && ./compile.sh`

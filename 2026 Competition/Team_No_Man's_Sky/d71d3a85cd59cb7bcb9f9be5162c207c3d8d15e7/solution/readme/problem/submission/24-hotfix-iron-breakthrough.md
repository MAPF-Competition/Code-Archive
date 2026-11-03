[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #24 — `7e70496` «hotfix» — **iron breakthrough (6218 tasks впервые!), но total = 5.455 (катастрофа vs #22)**

- **Total score:** **5.455** (под current_max после #24; #22 пересчёт = 7.076 остаётся лидером; #24 на 9-м месте среди наших, **−1.621 vs #22**).
- **Total tasks:** **35 220** (−35 814 vs #22; самый низкий task-count среди успешных сабмитов после #6=26475).
- **🎯 IRON BREAKTHROUGH:** **6218 tasks** — **впервые > 0 в MSEPIBTX-семействе** после долгой череды 0/8/0/0/0/0/2 у #12/#18/#19/#20/#21/#22/#23. Score 0.106 — далеко от LH (max=58660), но это **первый ненулевой результат**. Best наш всё ещё #8 TFOG = 18431/0.314 ★.
- **⚠ Catastrophic warehouse regression:** fulfill-A 12423→412 (**−97%!**), fulfill-B 27373→3761 (−86%), fulfill-C 13010→2255 (−83%). Гипотеза: hotfix включил какой-то flag/режим, который ломает warehouse-планирование (возможно тот же, что "enable iron and orz" в #23, но с другими side effects).
- **Также источник свежих current_max_global.** Главный сдвиг — **iron max +1061** (57599→58660): анонимный конкурент чуть улучшил iron. Остальное в шуме.
- **Конфиг:** "hotfix" — commit message не раскрывает деталей. Видимо это hotfix для чего-то, что не доработало в #23, но с unintended side effects на warehouse.
- **⚠ Warnings:** `[Invalid Actions]` на **11 из 11 карт** — **самый плохой показатель в истории**. Hotfix явно сломал executor invariants. Возможно, ровно это и привело к коллапсу warehouse-tasks (если invalid actions дисквалифицируются массово).
- **По картам vs #22:**

  | Карта     | #22 tasks | #24 tasks | Δ tasks | #22 score | #24 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      4827 |      7422 |  +2595  |     0.524 |     0.806 |  **+0.282** | win |
  | fulfill-A |     12423 |       412 | −12011  |     0.663 |     0.022 |  **−0.641** ⚠ | **catastrophic** −97% |
  | fulfill-B |     27373 |      3761 | −23612  |     0.408 |     0.056 |  **−0.352** ⚠ | catastrophic −86% |
  | fulfill-C |     13010 |      2255 | −10755  |     0.767 |     0.133 |  **−0.634** ⚠ | catastrophic −83% |
  | iron      |         0 |      6218 |  +6218  |     0.000 |     0.106 |  **+0.106** | **BREAKTHROUGH** — первый ненулевой |
  | maze-A    |       145 |       147 |    +2   |     0.784 |     0.795 |  +0.011 | в шуме |
  | maze-B    |       220 |       147 |   −73   |     0.965 |     0.645 |  **−0.320** ⚠ | regress |
  | orz       |      4929 |      9573 |  +4644  |     0.510 |     0.990 |  **+0.480** | huge win (близко к #23 LH=9670) |
  | rand-A    |      6645 |      4081 |  −2564  |     0.663 |     0.407 |  **−0.256** | regress |
  | room-A    |       638 |       708 |   +70   |     0.821 |     0.911 |  +0.090 | win |
  | room-B    |       824 |       496 |   −328  |     0.972 |     0.585 |  **−0.387** ⚠ | catastrophic regress |
  | **Total** | **71034** | **35220** | **−35814** | **7.076** | **5.455** | **−1.621** |

- **Семантика результата (extreme trade-off iron breakthrough vs warehouse collapse):**
  - **Wins:** iron +0.106 (BREAKTHROUGH), bos +0.282, orz +0.480 (close to LH), room-A +0.090, maze-A +0.011 — все на closed maps и iron.
  - **Catastrophic losses:** fulfill-A/B/C −0.641/0.352/0.634 (warehouse полностью сломан), room-B −0.387, maze-B −0.320, rand-A −0.256.
  - **Все 4 наших LH удерживаются** — #24 не побил наши max'ы на maze-B/orz/room-A/room-B. Хотя на orz и room-A очень близко (0.990 и 0.911).
  - **iron + invalid actions:** возможно эти два факта связаны. iron-fix мог потребовать ослабления executor invariants, что вызывает invalid actions на warehouse (где правила строже).
- **Vs flagship #22:** −1.621 total. 5 wins, 6 catastrophic losses. **Худший trade-off** ratio в истории — iron breakthrough (+0.106) не компенсирует warehouse collapse (−1.627).
- **Verdict:** #24 hotfix — **не новый flagship, но критически важный для исследования**:
  - **Iron breakthrough** — первый ненулевой результат в MSEPIBTX-семействе. Доказывает, что iron-fix возможен.
  - **Warehouse collapse** — побочный эффект, который надо локализовать. Если фикс iron не требует ломать warehouse — теоретически можем получить #22-base с iron > 0 → total 7.2-7.4.
  - **Invalid actions на 11/11** — серьёзный сигнал, что hotfix сломал что-то фундаментальное в executor'е.
  - **#22 остаётся flagship по total**. #24 — debug-сабмит для будущего fix-консолидации.

---
**Пересборка:** `git checkout 7e70496 -- solution/src/ && ./compile.sh`

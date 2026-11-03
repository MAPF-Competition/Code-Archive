[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #41 — `64df36e` «EPIBTX_LNS single-thread + op-inherit + connectivity-fix» — **🏆🏆🏆 НОВЫЙ ФЛАГМАН 9.722 (+0.353 vs #40); рекорд tasks 215311; «лучшее из обоих миров»**

- **Total score:** **9.722** на сервере (= 9.722 sum-then-round, точное совпадение). **🏆 НОВЫЙ ЛИДЕР +0.353 vs #40=9.369** — крупнейший скачок с #36→#37.
- **Total tasks:** **215 311** — рекорд (+14 373 vs #40=200 938).
- **Конфиг:** = #40 (connectivity-fix split verify остаётся в коде) + planner **EPIBTX → EPIBTX_LNS** (single-thread LNS destroy/repair + op_inherit warm-start, op_inherit уже true в kDefaults). Ровно одна правка vs #40: вернули LNS-планер (реверт к 2026-06-12 #36 combined-track planner-конфигу; GG ENABLE, PRIORITY_TPG, dijkstra DHM без изменений). Default-off heatmap-knobs не затронуты (byte-identical at defaults).
- **«Лучшее из обоих миров»:** connectivity-fix #40 чинит iron/bos (multi-component + plain throughput), LNS оптимизирует warehouse/rand-A — **комплементарны**; #41 соединил оба в один сабмит.
- **🏆 LH=0 у #41 — флагман по БАЛАНСУ.** Не поставил ни одного нового потолка: каждая карта чуть ниже нашего же прошлого max (iron 79461<80661 #40, bos 9169<9538 #40, fulfill-B 69980<69995 #39, fulfill-A/rand-A/room-A/orz < наши best). Но СУММА — наивысшая в истории. ★ best room-B (889, обновил #38 888).
- **По картам vs #40 (одна правка — planner plain EPIBTX → EPIBTX_LNS):**

  | Карта     | #40 tasks | #41 tasks |  Δ tasks | #40 score | #41 score | Δ score | Комментарий |
  |-----------|----------:|----------:|---------:|----------:|----------:|--------:|-------------|
  | bos       |      9538 |      9169 |    −369  |   **1.000 🏆** |     0.961 |  −0.039 | plain чуть лучше |
  | fulfill-A |     21468 |     22739 |   +1271  |     0.927 |     0.982 |  +0.055 | LNS лучше |
  | fulfill-B |     58288 |     69980 |  +11692  |     0.833 |     1.000 |  +0.167 | LNS лучше (−15 до LH) |
  | fulfill-C |     13016 |     13188 |    +172  |     0.746 |     0.756 |  +0.010 | LNS чуть лучше |
  | iron      |     80661 |     79461 |   −1200  |   **1.000 🏆** |     0.985 |  −0.015 | plain чуть лучше |
  | maze-A    |       180 |       184 |      +4  |     0.947 |     0.968 |  +0.021 | LNS лучше |
  | maze-B    |       204 |       214 |     +10  |     0.813 |     0.853 |  +0.040 | LNS лучше |
  | orz       |      7486 |      6764 |    −722  |     0.623 |     0.563 |  −0.060 | plain лучше |
  | rand-A    |      8277 |     11860 |   +3583  |     0.567 |     0.813 |  +0.246 | **LNS лучше (огромн.)** |
  | room-A    |       945 |       863 |     −82  |     0.995 |     0.908 |  −0.087 | plain лучше |
  | room-B    |       875 |       889 |     +14  |     0.918 |   **0.933 ★** |  +0.015 | LNS лучше (★ best) |
  | **Total** | **200938** | **215311** | **+14373** | **9.369** | **9.722** | **+0.353** |

- **Семантика — LNS-выигрыши на warehouse/rand-A доминируют:**
  - **LNS лучше:** rand-A +0.246 (!), fulfill-B +0.167, fulfill-A +0.055, maze-B +0.040 — LNS destroy/repair оптимизирует плотный warehouse/random.
  - **plain чуть лучше:** room-A −0.087, orz −0.060, bos −0.039, iron −0.015 — LNS-overhead крошечно тормозит, потери малы.
  - Net +0.353: LNS-warehouse/rand-A >> plain-преимущества на iron/orz/room-A/bos.
- **⚠ Warnings:** `[Invalid Schedules]` orz; `[Invalid Actions]` на 10/11 (чисто maze-A).
- **Verdict:** **EPIBTX_LNS(single-thread) поверх connectivity-fix #40 — текущий оптимум, рекорд 9.722.** Связка connectivity-fix (iron/bos) + LNS (warehouse/rand-A) комплементарна; реверт к #36-planner поверх багфикса #40 дал лучший результат проекта. Следующий апсайд: добрать orz/fulfill-C/room-A до LH + мини-тюнинг LNS-бюджета на iron (вернуть iron-LH без потери warehouse). **POTENTIAL = 10.572.**

## Сводка «что принёс»

Что принёс #41 (EPIBTX_LNS single-thread + op-inherit + connectivity-fix):
- **🏆 НОВЫЙ ФЛАГМАН 9.722 (рекорд tasks 215311 и score, +0.353 vs #40=9.369).** Planner EPIBTX → EPIBTX_LNS (single-thread LNS destroy/repair + op_inherit warm-start) поверх connectivity-fix #40 (split verify остаётся в коде). **«Лучшее из обоих миров»** — соединил iron/bos прорыв #40 с LNS-выигрышами на warehouse/rand-A.
- **LNS вернул то, что #40-plain терял** (vs #40): fulfill-B 58288→69980 (+11692), rand-A 8277→11860 (+3583), fulfill-A 21468→22739 (+1271), fulfill-C +172, maze-A/B + room-B небольшие плюсы.
- **Чуть уступил plain** (vs #40): iron 80661→79461 (−1200), orz 7486→6764 (−722), bos 9538→9169 (−369), room-A 945→863 (−82) — крошечные потери против warehouse/rand-A gain. **Net +14373 tasks.**
- **LH=0 у #41 — флагман по БАЛАНСУ.** Каждая карта чуть ниже нашего же прошлого max (iron<80661 #40, bos<9538 #40, fulfill-B 69980<69995 #39, fulfill-A/rand-A/room-A/orz < наши best) — нового потолка #41 не поставил, но СУММА выше всех. В портфеле те же 6 LH (прошлых сабов); #41 взял ★ best room-B (889>888 #38).
- **⚠** `[Invalid Schedules]` orz; `[Invalid Actions]` на 10/11 (чисто maze-A).
- **Вывод: EPIBTX_LNS(single-thread) поверх connectivity-fix #40 — текущий оптимум** (connectivity-fix чинит iron/bos, LNS оптимизирует warehouse/rand-A — комплементарны). Следующий апсайд: добрать orz/fulfill-C/room-A (где LNS чуть уступает) до LH → POTENTIAL 10.572.

---
**Пересборка:** `git checkout 64df36e -- solution/src/ && ./compile.sh`

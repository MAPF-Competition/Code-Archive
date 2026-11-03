[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #28 — `ff50803` «fix stale iron comment: .iron сейчас true (включён); disabled => STOP-all, не DEFAULT-стек» — **★ NEW best fulfill-C + iron NEW max, но orz=0 catastrophic**

- **Total score:** **6.546** (под current_max после #28; **−0.952 vs #25=7.498**; +0.048 vs #22=6.894). На 4-м месте среди наших.
- **Total tasks:** **67 837** (−9642 vs #25=77479 — orz=0 главная причина).
- **★ NEW best на fulfill-C:** 13215/0.758 — **обновили #22=13010/0.746 на +205 tasks (+1.6%)**. **Первое улучшение fulfill-C с #22**.
- **🎯 iron NEW max в MSEPIBTX-семействе:** 6481 tasks — **обновили #24=6218 (+263 tasks, +4%)**, новый рекорд iron MSEPIBTX (история: 0/8/0/0/0/0/2/6218/6094/5066/5607/**6481**).
- **🚨 CATASTROPHIC orz=0:** −12015 tasks vs #25. Commit message раскрывает: "disabled => STOP-all" — orz попал в "disabled" режим и получил STOP-all (все агенты стоят). **Но #25 max=12015 удерживает LH**.
- **Также источник свежих current_max_global.** Главные сдвиги: **bos +236** (9204→9440), **fulfill-C +321** (17113→17434), **maze-B +7** (228→235 — **#19 LH потерян!**). Анонимные конкуренты улучшаются на этих картах.
- **Конфиг:** "fix stale iron comment: .iron сейчас true (включён); disabled => STOP-all, не DEFAULT-стек" — fix комментария в коде про iron + признание побочного эффекта "disabled" режима (STOP-all).
- **⚠ Warnings:** `[Invalid Actions]` на 9 из 11 карт (maze-A, orz без warning — orz logically no warning при 0 tasks).
- **По картам vs #25:**

  | Карта     | #25 tasks | #28 tasks | Δ tasks | #25 score | #28 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7215 |      7420 |  +205   |     0.764 |     0.786 |  +0.022 | win |
  | fulfill-A |     10572 |     11611 |  +1039  |     0.563 |     0.618 |  **+0.055** | win |
  | fulfill-B |     21018 |     21526 |  +508   |     0.311 |     0.319 |  +0.008 | win small |
  | fulfill-C |     12804 |     13215 |  +411   |     0.734 |   **0.758 ★** |  **+0.024** | **★ NEW best** |
  | iron      |      6094 |      6481 |  +387   |     0.103 |     0.110 |  **+0.007** | **NEW max в MSEPIBTX** |
  | maze-A    |       149 |       151 |    +2   |     0.805 |     0.816 |  +0.011 | small win |
  | maze-B    |       178 |       161 |   −17   |     0.757 |     0.685 |  **−0.072** | regress + max +7 (LH потерян) |
  | orz       |     12015 |         0 |  −12015 |     1.000 🏆 |     0.000 |  **−1.000** ⚠ | **CATASTROPHIC (STOP-all)** (но #25 max=12015 удерживает 🏆) |
  | rand-A    |      5904 |      5733 |   −171  |     0.578 |     0.561 |  −0.017 | small regress |
  | room-A    |       715 |       722 |    +7   |     0.920 |     0.929 |  +0.009 | small win |
  | room-B    |       815 |       817 |    +2   |     0.961 |     0.963 |  +0.002 | паритет |
  | **Total** | **77479** | **67837** | **−9642** | **7.498** | **6.546** | **−0.952** |

- **Семантика результата:**
  - **Wins на 9 картах** vs #25 (включая ★ NEW fulfill-C, iron NEW max).
  - **CATASTROPHIC loss на orz=0** — главный блокер. "disabled => STOP-all" — orz попал в disabled mode и STOP-all.
  - **maze-B max +7** анонимному — мы потеряли LH (#19=228, max=235). #28 = 161 (далеко).
  - **iron breakthrough улучшен** (6481, +4% vs #24=6218 рекорд).
- **Vs flagship #25:** Net Δ = **−0.952** total. 9 wins (включая 2 ★), 2 losses. Но orz catastrophic loss перевешивает все wins.
- **Verdict:** #28 — **не flagship**, но **полезный для исследования**:
  - **★ NEW best на fulfill-C** (13215 — первое улучшение с #22).
  - **iron NEW max в MSEPIBTX** (6481).
  - **orz=0 — must-fix** (вернуть orz в active mode).
  - **#25 SYNC STEP остаётся flagship**. #28 — promising direction (iron + warehouse), но требует orz fix.

---
**Пересборка:** `git checkout ff50803 -- solution/src/ && ./compile.sh`

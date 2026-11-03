[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #29 — `17800d7` «config: disable orz test (.orz=false) for EPIBTX STEP submission» — **★ NEW best fulfill-A 13671/0.718, NEW max iron 6632; orz=0 (temp safe); 3 LH потеряны через рывок анонимного**

- **Total score:** **6.084** (5-е место среди наших; −1.227 vs #25=7.311 после пересчёта).
- **Total tasks:** **63 560** (−6745 vs #28=67837; −13919 vs #25=77479).
- **Конфиг:** "disable orz test (.orz=false)" — **temporary safe-config перед EPIBTX STEP submission**: orz отключён (`.orz=false` → is_test_disabled → STOP-all, orz score=0, без solve/краша). Причина: orz падает на eval с Exit Code 1, локально не воспроизводится. **TODO: root-cause + вернуть `.orz=true`**.
- **⚠ Warnings:** `[Invalid Actions]` на 9 из 11 карт (maze-A без warning; orz отсутствует) — тот же уровень.
- **Главные сдвиги max_global vs #28** (за счёт **рывка анонимного конкурента**):
  - **room-A 777→830 (+53, #23 LH потерян!)** — анонимный обогнал нас.
  - **room-B 848→953 (+105, #23 LH потерян!)** — гигантский рывок +12%.
  - **maze-B 235→240 (+5)** — анонимный продолжает.
  - **fulfill-A 18786→19040 (+254)** — кто-то улучшил fulfill-A.
  - Остальное в шуме.
- **По картам vs #28 (тот же base, доработки):**

  | Карта     | #28 tasks | #29 tasks | Δ tasks | #28 score | #29 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      7420 |      7607 |   +187  |     0.786 |     0.806 |  +0.020 | win |
  | fulfill-A |     11611 |     13671 |  +2060  |     0.610 |   **0.718 ★** |  **+0.108** | **NEW ★ best** (+18% tasks vs #28) |
  | fulfill-B |     21526 |     21469 |    −57  |     0.319 |     0.318 |  −0.001 | паритет |
  | fulfill-C |     13215 |      6549 |  −6666  |   **0.759 ★** | 0.376 |  **−0.383** ⚠ | **catastrophic** (но #28 max=17418 удерживает ★) |
  | iron      |      6481 |      6632 |   +151  |     0.109 |     0.112 |  +0.003 | **NEW max iron в MSEPIBTX** |
  | maze-A    |       151 |       156 |    +5   |     0.816 |     0.843 |  +0.027 | win |
  | maze-B    |       161 |       165 |    +4   |     0.671 |     0.688 |  +0.017 | win |
  | orz       |         0 |         0 |     0   |     0.000 |     0.000 |   0     | оба catastrophic |
  | rand-A    |      5733 |      5840 |   +107  |     0.561 |     0.572 |  +0.011 | small win |
  | room-A    |       722 |       695 |    −27  |     0.870 |     0.837 |  −0.033 | loss + max +53 (LH потерян) |
  | room-B    |       817 |       776 |    −41  |     0.857 |     0.814 |  −0.043 | loss + max +105 (LH потерян) |
  | **Total** | **67837** | **63560** | **−4277** | **6.359** | **6.084** | **−0.275** |

- **Семантика результата:**
  - **Главный win:** ★ NEW best на fulfill-A — впервые с #22 (12423) обновили warehouse-A на +10%.
  - **Главный loss:** fulfill-C catastrophic −50% tasks (13215→6549). Возможно конфликт с iron-fix (когда iron включён, что-то ломается на fulfill-C).
  - **iron NEW max в MSEPIBTX** (6632) — поступательное улучшение vs #28=6481.
  - **3 LH потеряны через анонимного**: room-A (max +53), room-B (max +105), плюс уже потерянный maze-B.
- **Vs flagship #25:** Net Δ = **−1.227** total. 4 wins (включая ★ fulfill-A), 4 losses, 3 паритета. orz=0 + fulfill-C loss + 3 LH потери перевешивают wins.
- **Verdict:** #29 — **temporary safe-config**, не flagship:
  - **★ NEW best на fulfill-A** (13671) — реальный прогресс в коде.
  - **NEW max iron в MSEPIBTX** (6632).
  - **orz=0 — temporary**: must root-cause Exit Code 1 на eval.
  - **3 LH потеряны через анонимного** — нужно догнать на room-A/B (gap +53/+105) и maze-B (+5).
  - **#25 SYNC STEP остаётся flagship**. #29 показал, что iron+warehouse-direction работает, но fulfill-C regression — критичный сигнал.

---
**Пересборка:** `git checkout 17800d7 -- solution/src/ && ./compile.sh`

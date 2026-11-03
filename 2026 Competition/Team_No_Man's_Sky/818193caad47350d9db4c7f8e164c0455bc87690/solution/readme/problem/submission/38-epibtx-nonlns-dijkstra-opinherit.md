[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #38 — `3f8c202` «EPIBTX (non-LNS) + dijkstra + op-inheritance (plan task 1)» — **РЕГРЕССИЯ (8.809, 3-е); op-inheritance + откат LNS не помог, но 3 NEW ★ best на «медленных для LNS» картах**

- **Total score:** **8.809** (sum-then-round; 8.811 на сервере). **3-е место** (#37=9.540 флагман > #36=8.868 > #38=8.809). **Регрессия −0.731 vs #37.**
- **Total tasks:** 172 149 (+1.4K vs #37 по tasks, но score сильно ниже — LH потеряны).
- **Конфиг:** vs #37 две переменные: planner **EPIBTX_LNS → EPIBTX (non-LNS)** + **op_inherit=true** (порт operation-inheritance warm-start 02a4499 на dijkstra-флагман). Inheritance prefix-bias (get_smart_dist_IMPL) + recompute_objective_unbiased сосуществуют с dijkstra в async worker; solve_passes=2 (async форсит ≥2 под op_inherit). Остальное = #36/#37 (dijkstra все карты кроме iron, STEP, GG ENABLE, PRIORITY_TPG, TOPK BG+reassign).
- **★ 3 NEW best** (на картах, где LNS «тормозил» бюджет): bos (9296/0.979, обновили #36=9290), iron (57299/0.812, обновили #36=56743), room-B (888/0.932, обновили #37=885).
- **⚠ Warnings:** `[Invalid Schedules]` на fulfill-A/iron/orz; `[Invalid Actions]` на 10/11 (чисто maze-B).
- **По картам vs #37 (две переменные: LNS→non-LNS + op_inherit):**

  | Карта     | #37 tasks | #38 tasks | Δ tasks | #37 score | #38 score | Δ score | Комментарий |
  |-----------|----------:|----------:|--------:|----------:|----------:|--------:|-------------|
  | bos       |      9120 |      9296 |   +176  |     0.961 |   **0.979 ★** |  +0.018 | win (non-LNS быстрее) |
  | fulfill-A |     22441 |     21116 |  −1325  |     1.000 |     0.941 |  −0.059 | LH потерян |
  | fulfill-B |     69739 |     57929 | −11810  |     1.000 |     0.831 |  **−0.169** | LH потерян (LNS-gain ушёл) |
  | fulfill-C |      8416 |      9104 |   +688  |     0.483 |     0.522 |  +0.039 | win |
  | iron      |     52703 |     57299 |  +4596  |     0.746 |   **0.812 ★** |  **+0.066** | win (LNS не тормозит) |
  | maze-A    |       182 |       175 |     −7  |     0.984 |     0.946 |  −0.038 | loss |
  | maze-B    |       211 |       185 |    −26  |     0.876 |     0.768 |  **−0.108** | loss |
  | orz       |      6762 |      7268 |   +506  |     0.563 |     0.605 |  +0.042 | win |
  | rand-A    |     13948 |      8035 |  −5913  |     1.000 |     0.576 |  **−0.424** | **LH потерян (огромный)** |
  | room-A    |       950 |       854 |    −96  |     1.000 |     0.899 |  **−0.101** | LH потерян |
  | room-B    |       885 |       888 |     +3  |     0.929 |   **0.932 ★** |  +0.003 | win |
  | **Total** | **185357** | **172149** | **−13208** | **9.540** | **8.809** | **−0.731** |

- **Семантика — откат LNS→non-LNS доминирует:**
  - **Потери на LNS-картах:** rand-A −0.424 (!), fulfill-B −0.169, room-A −0.101, fulfill-A −0.059 — все, где #37's LNS отвоевал LH. Без LNS выигрыши исчезли.
  - **Выигрыши на «медленных для LNS»:** iron +0.066, orz +0.042, fulfill-C +0.039, bos +0.018 — там non-LNS (быстрее) + op-inheritance дали +tasks → 3 NEW ★ best.
  - Net −0.731: LNS-потери >> non-LNS-выигрыши.
- **Verdict:** #38 — **регрессия, op-inheritance не оправдался**:
  - **Откат LNS → EPIBTX — главная причина** (теряем 4 LH, которые LNS отвоевал). op-inheritance дал лишь маржинальный + на iron/orz/fulfill-C — не компенсирует.
  - **#37 EPIBTX_LNS остаётся флагманом (9.540).** LNS критичен для warehouse/rand-A LH; op-inheritance без LNS — тупик.
  - **3 NEW ★ best** (bos/iron/room-B) показывают: на «тугобюджетных» картах (iron/orz) LNS-overhead вредит, быстрый EPIBTX там лучше → кандидат на **per-map гейт LNS vs EPIBTX**.
  - **POTENTIAL = 10.410.**

## Сводка «что принёс»

Что принёс #38 (EPIBTX non-LNS + dijkstra + op-inheritance):
- **РЕГРЕССИЯ по total (актуализ. 8.752 vs #37=9.462, vs #36=8.811):** op-inheritance warm-start + откат LNS→EPIBTX не помог — на лидерборд-картах (fulfill-A/B, rand-A, room-A) #38 далеко от #37's LNS-уровня.
- **НО +tasks vs #37** на iron (52703→57299), bos (9120→9296), orz (6762→7268), fulfill-C (8416→9104), room-B (885→888) — где LNS «тормозил» бюджет. Это дало **3 NEW ★ best** (bos 0.979, iron 0.812, room-B 0.932).
- **Сервер 8.811 (актуализ. 8.752), tasks 172149** (+1.4K vs #37 по tasks, но score ниже; #39 позже взял рекорд tasks 186581).
- **⚠ `[Invalid Schedules]`** на fulfill-A/iron/orz; `[Invalid Actions]` на 10/11 (чисто maze-B).
- **Вывод:** op-inheritance + non-LNS — тупик; **#37's LNS остаётся флагманом.** LNS-выигрыши на warehouse/rand-A (LH) перевешивают потери на iron/orz/bos.
- **Гипотеза подтверждена:** локальный бенч давал LNS +22.6% vs EPIBTX (без dijkstra); на eval LNS поверх dijkstra дал +0.355 → **LNS и dijkstra КОМПЛЕМЕНТАРНЫ** (оба лучше используют бюджет/heuristic, не мешая друг другу). **Без op-inheritance** (наследование операций ВЫКЛЮЧЕНО в этом сабмите).

---
**Пересборка:** `git checkout 3f8c202 -- solution/src/ && ./compile.sh`

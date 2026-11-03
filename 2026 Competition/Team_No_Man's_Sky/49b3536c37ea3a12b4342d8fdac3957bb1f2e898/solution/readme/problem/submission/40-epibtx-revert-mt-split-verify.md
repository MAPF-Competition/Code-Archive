[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #40 — `bd4cac8` «EPIBTX (revert MT) + split connectivity verify» — **🏆 БЫЛ ФЛАГМАН (9.369, до #41); iron 80661 (+41% ПРОРЫВ) + bos 9538 — 2 NEW LH (держит обе); первый >200K tasks**

- **Total score:** **9.370** на сервере (актуализир. 9.369 sum-then-round). **🏆 НОВЫЙ ЛИДЕР +0.066 vs #37=9.303** (под общим current_max от #40).
- **Total tasks:** **200 938** — рекорд, впервые >200K (+15 581 vs #37=185 357).
- **🏆🏆 2 NEW Line Honours:** **iron 80661/1.000** (ПРОРЫВ +41% с #38 57299 — это был наш прошлый потолок) + **bos 9538/1.000** (split connectivity-verify). + fulfill-B/rand-A #39, room-A #37, orz #25 = **6 LH в портфеле.**
- **Конфиг:** vs #37/#39 две правки: (1) planner **PEPIBTX_LNS2 → EPIBTX** (plain single-thread, без LNS и без MT); (2) split `verify_agents_tasks_connected` на `verify_agents_connected` (раз, на первом plan-call — preprocess не видит позиций агентов, `curr_states` пуст) + `verify_new_tasks_connected` (на каждый plan-call, `env->new_tasks`-локации раскрываются со временем через `numTasksReveal`); base теперь — **крупнейшая физическая компонента** (был агент 0), общий кэш BFS-маски.
- **Почему iron +41%:** plain EPIBTX без MT-оверхеда (MT-версия буксовала на 10K агентов / 1.8M клеток) + корректная connectivity-проверка → радикальный рост throughput. Подъём iron-max 70605→80661 ретроспективно обрушил iron-скоры всех LNS/MT-сабов (52-57K → ~0.65).
- **Почему bos LH:** bos физически многокомпонентна (28 comp), 4 агента + 52 task-локации сидят в изолятах; старый base=агент 0 мог оказаться в изоляте → ASSERT 200/201 / обвал. Split-verify по крупнейшей компоненте + отдельная проверка task-локаций это исправили (9296→9538).
- **По картам vs #37 (revert MT→plain + connectivity-fix):**

  | Карта     | #37 tasks | #40 tasks |  Δ tasks | #37 score | #40 score | Δ score | Комментарий |
  |-----------|----------:|----------:|---------:|----------:|----------:|--------:|-------------|
  | bos       |      9120 |      9538 |    +418  |     0.956 |   **1.000 🏆** |  +0.044 | **NEW LH** (connectivity) |
  | fulfill-A |     22441 |     21468 |    −973  |     0.969 |     0.927 |  −0.042 | plain без LNS |
  | fulfill-B |     69739 |     58288 |  −11451  |     0.996 |     0.833 |  −0.163 | plain без LNS |
  | fulfill-C |      8416 |     13016 |   +4600  |     0.483 |     0.746 |  +0.263 | plain win |
  | iron      |     52703 |     80661 |  +27958  |     0.653 |   **1.000 🏆** |  +0.347 | **NEW LH ПРОРЫВ +41%** |
  | maze-A    |       182 |       180 |      −2  |     0.958 |     0.947 |  −0.011 | ~ |
  | maze-B    |       211 |       204 |      −7  |     0.841 |     0.813 |  −0.028 | loss |
  | orz       |      6762 |      7486 |    +724  |     0.563 |     0.623 |  +0.060 | plain win |
  | rand-A    |     13948 |      8277 |   −5671  |     0.956 |     0.567 |  −0.389 | **plain без LNS (−43%)** |
  | room-A    |       950 |       945 |      −5  |   **1.000 🏆** |     0.995 |  −0.005 | ~ (LH у #37) |
  | room-B    |       885 |       875 |     −10  |     0.929 |     0.918 |  −0.011 | loss |
  | **Total** | **185357** | **200938** | **+15581** | **9.303** | **9.369** | **+0.066** |

- **Семантика — connectivity-fix + plain-speed выигрывают «тяжёлые» карты, LNS-потеря бьёт по warehouse/rand-A:**
  - **Выигрыши:** iron +0.347 (ПРОРЫВ), bos +0.044 (NEW LH), fulfill-C +0.263, orz +0.060 — plain EPIBTX быстрее + connectivity чинит большие/многокомпонентные карты.
  - **Потери:** rand-A −0.389 (нет LNS!), fulfill-B −0.163, fulfill-A −0.042 — где LNS отвоёвывал LH у #37/#39.
  - Net +0.066: iron-прорыв перевесил LNS-потери.
- **⚠ Warnings:** `[Invalid Schedules]` на fulfill-A/iron/orz; `[Invalid Actions]` на 10/11 (чисто maze-A).
- **Verdict:** **plain EPIBTX + split connectivity-verify — прорыв на iron/bos, новый флагман.** Connectivity-verify split — чистый багфикс (держать всегда). Главный апсайд: **соединить iron/bos прорыв #40 с LNS-выигрышами #37/#39 на warehouse/rand-A** — вернуть LNS (single-thread или починить MT) поверх connectivity-base, либо per-map гейт LNS vs plain → к **POTENTIAL = 10.571.**

## Сводка «что принёс»

Что принёс #40 (EPIBTX revert MT + split connectivity verify):
- **🏆 БЫЛ ФЛАГМАН (9.369, до #41); первый >200K tasks: 200938.** Revert planner PEPIBTX_LNS2 → plain EPIBTX (single-thread, без LNS/MT) + split `verify_agents_tasks_connected` на `verify_agents_connected` (раз, на первом plan-call) + `verify_new_tasks_connected` (каждый plan-call; base = крупнейшая физическая компонента, был агент 0). Держит iron/bos LH и после #41.
- **🏆🏆 2 NEW LH — iron 80661 (ПРОРЫВ +41% с #38 57299) + bos 9538.** iron: plain EPIBTX без MT-оверхеда + connectivity-fix радикально поднял throughput на 10K-агентной карте. bos: split-verify чинит multi-component карту (bos = 28 физических компонент; раньше base=агент 0 мог сидеть в изоляте → ASSERT/обвал). Подъём iron-max 70605→80661 ретроспективно обрушил iron-скоры всех LNS/MT-сабов (~52-57K → ~0.65) → #37/#39 упали ниже #40.
- **Цена plain-EPIBTX (нет LNS-оптимизации):** rand-A 14593→8277 (−43%, отдали LH #39), fulfill-A (23137→21468), fulfill-B (69995→58288), fulfill-C/maze-A/maze-B просели. На warehouse/rand-A LNS (#37/#39) сильно лучше.
- **Конкурент за это время** обошёл fulfill-A (max≈23159 > 23137), maze-A (≈190 > 185), maze-B (≈251 > 228) → #39 потерял fulfill-A/maze-A LH (теперь 0.999/0.974 ★).
- **6 LH** (iron/bos #40 + fulfill-B/rand-A #39 + room-A #37 + orz #25). **POTENTIAL 10.426→10.571** (iron-потолок 80661 = наш LH).
- **⚠** `[Invalid Schedules]` на fulfill-A/iron/orz; `[Invalid Actions]` на 10/11 (чисто maze-A).
- **Вывод: plain EPIBTX + connectivity-fix — прорыв на iron/bos, но теряет warehouse/rand-A без LNS.** Главный апсайд: **вернуть LNS (или починить LNS-MT) поверх connectivity-base / per-map гейт** — LNS на rand-A/warehouse, plain на iron/bos → к POTENTIAL 10.571. Split connectivity-verify — чистый багфикс, держать всегда.

---
**Пересборка:** `git checkout bd4cac8 -- solution/src/ && ./compile.sh`

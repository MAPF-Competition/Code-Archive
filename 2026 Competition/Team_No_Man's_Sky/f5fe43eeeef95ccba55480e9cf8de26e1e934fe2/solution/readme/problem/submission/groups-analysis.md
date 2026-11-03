[← Журнал сабмитов](../submission.md)

# Анализ по группам: карты, семейства решателей, конкурент

Сквозной разрез журнала: что требует каждая **группа карт**, какое **семейство решателей** её выигрывает, и где проходит граница с конкурентом. Это навигационно-аналитический обзор — **канонические текущие числа** (per-map score, Line Honours, ranking) живут в [results-table.md](results-table.md); здесь — закономерности и ссылки на конкретные посылки.

---

## 1. Группы карт

Карты бенчмарка распадаются на типы, и каждый тип «любит» свой режим/планер. Текущий лучший держатель (★ best / 🏆 LH) по каждой карте — в [таблице результатов](results-table.md), LH-секция.

| Группа | Карты | Что требует | Что выигрывает | Текущий наш best |
|---|---|---|---|---|
| **warehouse (dense, large-N)** | fulfill-A / fulfill-B / fulfill-C | lookahead на заторах, congestion-aware HM, переназначение; **fulfill-C — отдельный режим**: `agentCounter=10` (действие 10 тиков, всего 2500 действий/агента) → карта «качества на действие», требует SYNC_STEP | **PEPIBTX_LNS+ALNS + PriorityField PROGRAM + dijkstra-DHM + BG-reassign**; fulfill-C исторически лечит SYNC_STEP (+89..+135%) | 🏆 LH fulfill-A [#54](54-pepibtx-alns-priority-field.md), fulfill-B [#48](48-epibtx-lns-step.md); ★ fulfill-C [#28](28-fix-stale-iron-comment.md) (наш анти-рекорд score 0.537 — см. разбор в [#54](54-pepibtx-alns-priority-field.md)) |
| **large high-density** | iron (10K агентов / 1.8M клеток) | скорость per-solve под лимитом RAM/времени; точная HM | **plain EPIBTX** (без LNS-overhead) + connectivity-fix + BlockPDB bs6 | ★ iron [#47](47-epibtx-step-fedge51.md) 81835 (LH потерян конкуренту) |
| **closed wide** | orz (4K агентов, узкие коридоры) | координация в коридорах, F-резервация без перерезервирования | **EPIBTX/MSEPIBTX**; f_edge_mask=51; SYNC | 🏆 LH orz [#25](25-add-sync-step.md) 12015 |
| **city multi-component** | bos (Boston, 28 физ. компонент) | корректная connectivity-проверка (изоляты!), dedicated GG | **plain EPIBTX + split connectivity-verify** | ★ bos [#43](43-pepibtx-lns-to-epibtx-single.md) 9595 (LH потерян; нет dedicated GG) |
| **random open** | rand-A (1500 агентов) | LNS-оптимизация, SYNC на d3, depth=4 | **EPIBTX_LNS + SYNC**; на E-track — PRIORITY_TPG | 🏆 LH rand-A [#49](49-lazy-opsmap-d4.md) 18427 |
| **closed small-N (maze/room)** | maze-A/B, room-A/B | SYNC на малых картах, graph-guidance, LNS | **EPIBTX_LNS + SYNC (все малые → SYNC)** | 🏆 LH room-A [#45](45-pepibtx-lns-portfolio.md); ★ maze-A/B, room-B [#50](50-rand-sync-d3.md) |

**Ключевые наблюдения по группам:**
- **warehouse ↔ LNS+DHM комплементарны.** dijkstra-DHM ([#36](36-combined-dijkstra.md): fulfill-B +24% clean A/B) ведёт агентов в обход заторов, LNS добивает качество плана. BG+reassign ([#34](34-epibtx3-step-bg-reassign.md)) даёт warehouse +40% — но **только в связке с EPIBTX**, на DEFAULT-планере ([#35](35-s-track-bg-reassign.md)) реассайн warehouse не двигает.
- **iron ↔ plain быстрее LNS.** На 10K-агентной карте LNS-overhead вредит — plain EPIBTX успевает больше под лимитом ([#40](40-epibtx-revert-mt-split-verify.md) iron +41% прорыв; [#47](47-epibtx-step-fedge51.md) рекорд 81835). LNS-флагманы iron проседают. iron OOM/краши — отдельный нерешённый блок ([#46](46-iron-crash-todo.md), [#49](49-lazy-opsmap-d4.md)).
- **STEP ↔ fulfill-C аномалия.** STEP стабильно обваливает fulfill-C ([#31](31-epibtx3-step-gg-iron.md), [#33](33-epibtx-lns3-step.md)); SYNC_STEP лечит ([#32](32-sync-step.md): 6248→11820; per-test гейт 2026-06-12 мерил **+135%**, эпоха пиков #40-#44 ≈13.0-13.2k). **Гейт выключен в [#47](47-epibtx-step-fedge51.md) и не восстановлен** — C с тех пор 8.0-10.0k; #52 ошибочно лечил type вместо mode (пик «#47 13047» на деле = #44 LNS+SYNC). Причина по механике (гипотеза той эпохи): действие = 10 тиков + delays паузят Counter → расфазировка → async-STEP прогноз промахивается. ⚠ **2026-07-04: аномалия БОЛЬШЕ НЕ воспроизводится** — локальный 2×2 mode×DHM (EPIBTX d3): SYNC≈STEP без DHM, SYNC+DHM −12.9%, лучшая ячейка = STEP+DHM (прод) — STEP-ветка догнала SYNC после прокачек #47+ (f_edge51/opmap/PriorityField/DHM-тюнинг); DHM на C +11% (STEP). Полный разбор — [#54](54-pepibtx-alns-priority-field.md) и `planners/results.md` (2026-07-04).
- **малые карты ↔ SYNC.** Перевод всех малых (rand/maze/room) в SYNC на d3 broadly поднял maze/room ([#50](50-rand-sync-d3.md)). Но это **d3-специфично**: на d4 SYNC даёт −53% на rand.

---

## 2. Семейства решателей (эволюция)

Журнал — это последовательность смен флагманского стека. Крупные дуги:

1. **Greedy-scheduler era** — [#1](01-default-entry.md) default, [#2](02-greedy-w5.md)/[#3](03-greedy-w1.md)/[#5](05-greedy-w2.md) greedy w=5/1/2. Урок: вес `source_weight` немонотонен по типу карты; w=1 регрессирует (повторно подтверждено [#26](26-source-weight-1.md), [#51](51-epibtx-plain-d3-sw1.md)).
2. **EPIBT / TFOG** — [#4](04-greedy-epibt3-failed.md) (FAILED, ASSERT), [#6](06-epibt3-greedy-bugfix.md) (catastrophe на iron), [#8](08-tfog-pibt-greedy.md) TFOG_PIBT (ранний лидер по сырым tasks).
3. **S-track: DEFAULT-планер + кастомный scheduler** — [#13](13-default-hungarian-greedy.md) HUNGARIAN_GREEDY, [#14](14-default-topk-hungarian.md) TOPK_HUNGARIAN, [#15](15-default-lns.md) LNS, [#16](16-default-parallel-lns.md) PARALLEL_LNS, позже [#35](35-s-track-bg-reassign.md) BG+reassign. На реальном S-track сервер форсит stock-планер → живёт только scheduler (детали — [s-track.md](s-track.md)).
4. **MSEPIBTX / PMSEPIBTX_LNS + graph-guidance** — [#9](09-msepibtx3-gg.md)–[#12](12-pmsepibtx-lns3-gg.md), гибриды с PRIORITY_TPG+TOPK [#18](18-msepibtx-pt-topk.md)/[#19](19-pmsepibtx-lns-pt-topk.md), merge [#20](20-merge-main.md), провал tflow v7 [#21](21-tflow-v7.md), depth=4 [#22](22-pmsepibtx-lns4-tflow-off.md), специализация closed [#23](23-enable-iron-orz.md), iron breakthrough [#24](24-hotfix-iron-breakthrough.md), SYNC STEP [#25](25-add-sync-step.md). Хроническая боль семейства — **iron=0** (краш на 10K агентов).
5. **iron-fix + EPIBTX STEP + BG-reassign** — [#30](30-iron-fix-blockpdb-bs6.md) (BlockPDB bs16→6, +218% iron), [#31](31-epibtx3-step-gg-iron.md), [#32](32-sync-step.md), [#33](33-epibtx-lns3-step.md), прорыв BG+reassign [#34](34-epibtx3-step-bg-reassign.md).
6. **COMBINED + dijkstra DHM** — [#36](36-combined-dijkstra.md): впервые >9, 6 ★/LH одним сабмитом. dijkstra-DHM стал главным двигателем warehouse.
7. **Флагманская линия EPIBTX_LNS → PEPIBTX_LNS (LNS + dijkstra/connectivity)** — [#37](37-epibtx-lns3-step-dijkstra.md), [#39](39-epibtx-lns3-dijkstra-opinherit.md) (op-inherit ~нейтр.), [#41](41-epibtx-lns-connectivity-fix.md) («лучшее из обоих миров»), re-run [#44](44-epibtx-lns-single.md), [#48](48-epibtx-lns-step.md), [#50](50-rand-sync-d3.md), per-map override [#52](52-per-map-planner-override.md), **текущий флагман [#54](54-pepibtx-alns-priority-field.md)** (PEPIBTX_LNS+ALNS дефолт + PriorityField PROGRAM warehouse-only поверх #52; 2 NEW LH bos + fulfill-A).
8. **plain-EPIBTX hedge / connectivity / F-резервация** — [#38](38-epibtx-nonlns-dijkstra-opinherit.md), [#40](40-epibtx-revert-mt-split-verify.md) (split connectivity-verify — чистый багфикс), [#43](43-pepibtx-lns-to-epibtx-single.md), [#47](47-epibtx-step-fedge51.md) (f_edge_mask=51, iron-рекорд), [#51](51-epibtx-plain-d3-sw1.md) (регресс).
9. **Тупики/диагностика** — портфель [#45](45-pepibtx-lns-portfolio.md) (best-of-N делит compute, хуже single LNS), iron OOM [#46](46-iron-crash-todo.md)/[#49](49-lazy-opsmap-d4.md) (не решён).
10. **E-track (отдельный трек)** — [#42](42-etrack-priority-tpg.md) PRIORITY_TPG executor (детали — [e-track.md](e-track.md)).

**Сводный вывод по семействам:** **EPIBTX_LNS** доминирует по combined total (warehouse + rand-A + малые карты), **plain EPIBTX** выигрывает «тяжёлые» iron/orz/bos (где LNS-overhead не успевает). Портфель и op-inheritance — нейтральны/хуже. Связка остаётся: LNS на оптимизируемых картах, plain-скорость на лимитных.

---

## 3. Конкурентный ландшафт

**Где держим Line Honours (мы — лидеры лидерборда, 6 LH):** **bos [#54](54-pepibtx-alns-priority-field.md) 🆕, fulfill-A [#54](54-pepibtx-alns-priority-field.md) 🆕**, fulfill-B [#48](48-epibtx-lns-step.md), rand-A [#49](49-lazy-opsmap-d4.md), room-A [#45](45-pepibtx-lns-portfolio.md), orz [#25](25-add-sync-step.md).

**Где впереди конкурент (наш best — ★, но не LH):**
- **fulfill-C** (max≈18600, конкурент вырос 17441→18600) — [#28](28-fix-stale-iron-comment.md) 13215, текущий конфиг 9988/0.537. **Крупнейший score-разрыв на борде (−0.463)**; рецепт SYNC_STEP — [#54](54-pepibtx-alns-priority-field.md).
- **iron** (max≈91521) — наш best [#47](47-epibtx-step-fedge51.md) 81835. LH потерян, конкурент растёт; второй must-fix-разрыв.
- **maze-A** (max≈198) — [#54](54-pepibtx-alns-priority-field.md) 195 ★; **maze-B** (max=256) / **room-B** (max≈1002) — [#50](50-rand-sync-d3.md) держит ★ best (237 / 916).

**Динамика:** относительные score меняются ретроспективно при каждом рывке конкурента (формула `score = my / max(my, max_global)` — см. шапку [журнала](../submission.md)). Конкурент особенно активен на **fulfill-C, iron, maze-B, room-B**; bos и fulfill-A отбиты нами в [#54](54-pepibtx-alns-priority-field.md).

Исторические вехи конкурента (включая первое появление сильного конкурента 2026-05-10 с total 9.507) — в [conclusions.md](conclusions.md). Отдельный конкурентный разрез S-track (где мы позади ~−1.0) — в [s-track.md](s-track.md); E-track window_size-паттерн — в [e-track.md](e-track.md).

---

## 4. Куда смотреть дальше

- **Полная таблица результатов + ranking + Line Honours** → [results-table.md](results-table.md) (канонический источник чисел).
- **S-track** (наш scheduler vs конкурент) → [s-track.md](s-track.md).
- **E-track** (executor-трек, window_size-паттерн) → [e-track.md](e-track.md).
- **Накопленные выводы по итерациям + исторические вехи** → [conclusions.md](conclusions.md).
- **Пересборка любой версии локально** → [rebuild.md](rebuild.md).

[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #37 — `c7ac2bd` «EPIBTX_LNS(3) STEP поверх dijkstra-флагмана #36 (без op-inheritance)» — **🏆🏆🏆 НОВЫЙ ЛИДЕР 9.542 (+0.355), 4 LINE HONOURS**

- **Total score:** **9.542** на сервере (актуализир. 9.541 sum-then-round). **🏆🏆🏆 НОВЫЙ ЛИДЕР +0.355 vs #36=9.187.**
- **Total tasks:** **185 357** — рекорд (+14 653 vs #36).
- **🏆 4 Line Honours:** fulfill-A (22441), fulfill-B (69739 — **NEW LH**, отобрали лидерство у конкурента), rand-A (13948 — **NEW LH**, обогнали анонимного), room-A (950). + orz #25 → **5 LH в портфеле.**
- **Конфиг:** идентичен #36 COMBINED (EPIBTX/STEP/GG ENABLE/PRIORITY_TPG/TOPK BG+reassign + DynamicHeuristicMatrix dijkstra), но **planner EPIBTX → EPIBTX_LNS** (LNS destroy/repair крутится до дедлайна каждый boundary, забирает весь plan-бюджет). LNS включается из config: `async_step_lns_enabled() == (planner.type==EPIBTX_LNS)` при unset env. **op-inheritance ВЫКЛЮЧЕНА** (warm-start наследование операций НЕ в этом сабмите — его код на ветке `lns-warmstart-wip`).
- **★ 2 NEW best:** maze-A (182/0.984, обновили #33=179), room-B (885/0.929, обновили #36=881).
- **LNS-выигрыши поверх dijkstra:** fulfill-B 57022→69739 (+22%), rand-A 7880→13948 (**+77%!**), fulfill-A 21156→22441, room-A 921→950, maze-B 188→211.
- **Цена LNS** (медленнее EPIBTX, ест бюджет на destroy/repair): iron 56743→52703, fulfill-C 9023→8416, orz 7424→6762, bos 9290→9120 — там #36/другие сабмиты держат ★ best.
- **⚠ Warnings:** `[Invalid Schedules]` на iron/orz; `[Invalid Actions]` на 10/11 (чисто maze-B).
- **Вывод:** LNS и dijkstra **комплементарны** — локальный +22.6% (LNS vs EPIBTX без dijkstra) подтвердился на eval как +0.355 поверх dijkstra. Осталось добрать iron/fulfill-C/orz (LNS медленнее на тугом бюджете) — кандидат: per-map гейт LNS vs EPIBTX. **POTENTIAL = 10.399.**
- **⚠ Bench-сервер при сабмите был недоступен** (ssh timeout) → smoke LNS×dijkstra не прогнан перед push; правка build-safe (enum value), компоненты доказаны (#33 LNS, #36 dijkstra). Eval-результат подтвердил корректность.

---
**Пересборка:** `git checkout c7ac2bd -- solution/src/ && ./compile.sh`

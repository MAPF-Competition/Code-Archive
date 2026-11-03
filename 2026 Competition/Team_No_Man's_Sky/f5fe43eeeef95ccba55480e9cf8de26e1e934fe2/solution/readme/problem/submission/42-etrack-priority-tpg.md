[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #42 — `86fe488` «E-track: PRIORITY_TPG executor (planner/scheduler/mode→DEFAULT, guidance→DISABLE)» — **🏆 1-е место Execution Track (4.591 под #43 max); НЕ combined-флагман**

- **Трек:** Execution Track (E-track), отдельный от combined. Сервер форсит stock MAPFPlanner/TaskScheduler/Entry → значим только **executor = PRIORITY_TPG**. guidance DISABLE по правилу трека (чистый HM, `use_hm_distance=true`); HM bootstrap из `priority_tpg_executor::initialize_policy`.
- **`mode=DEFAULT` критично:** при STEP/SYNC_STEP/TICK `Executor::next_command` уходит в step/micro-planner и `return` (`executor_dispatch.cpp`, по commit-message), `executor.type` policy не вызывается — PRIORITY_TPG активен только при `mode=DEFAULT`.
- **Total: 4.351 (71 268 tasks)** под `current_max_global` от #50 — **🥈 2-е место E-track** (конкурент впереди 4.374, default 3.960). (Актуализ. 4.689 (#41) → 4.529 (#47) → 4.408 (#48) → 4.370 (#49) → 4.351 (#50); рост max'ов (rand-A нашими LH 17240→18427 + конкурентные iron/room-B) сжимает перевес #42, gap к конкуренту −0.010→−0.022→−0.023.) E-track делит max с combined, конфиг с DEFAULT planner идентичен на обоих треках → combined-скор = E-track скор (строка #42 в главной таблице).
- **Где PRIORITY_TPG выигрывает (5 карт):** rand-A 0.589 (vs 0.384 default — резко лучше на random/open), room-A/B, fulfill-C, maze-B. **Уступает:** bos/iron/orz/fulfill-A (длинный `window_size` 6/11 — executor менее значим, default-policy лучше) + fulfill-B/maze-A (конкурент силён).
- **⚠ Warnings:** `[Invalid Actions]` на fulfill-A/B/C, rand-A, room-B; чисто на bos/iron/maze-A/B/orz/room-A. `[Invalid Schedules]` нет.
- **Vs прошлый прогноз:** ожидали ~4.42 с SMART executor — PRIORITY_TPG существенно сильнее SMART на E-track. Полный разбор + апсайд (POTENTIAL 5.072 под #43) — в секции [«E-track»](e-track.md) выше.

---
**Пересборка:** `git checkout 86fe488 -- solution/src/ && ./compile.sh`

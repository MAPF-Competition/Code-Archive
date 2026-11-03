[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #16 — `dbe6941` «DEFAULT planner + PARALLEL_LNS scheduler»

S-track. Тот же LNS + multi-thread (`kDefaults.threads=30`) + ALT (A* with Landmarks) HM для iron (`alt_landmarks=20`). Регрессия −0.153 vs #15 — overhead thread sync съедает выигрыш на быстрых reschedule (maze-B, room-B) и больших N (iron −38% vs #15). ALT для iron не дал ожидаемого качества fallback'а.

---
**Пересборка:** `git checkout dbe6941 -- solution/src/ && ./compile.sh`

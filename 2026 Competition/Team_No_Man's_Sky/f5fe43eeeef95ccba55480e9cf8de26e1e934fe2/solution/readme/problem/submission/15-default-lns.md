[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #15 — `dc7f44e` «DEFAULT planner + LNS scheduler»

S-track. LNS scheduler с persistent state warm-start (сохраняет `task → robot` map между тиками, отбрасывает истёкшие пары). Wins на щедрых бюджетах (fulfill-A, room-A, maze-B), регрессия на туго-budget и быстро-меняющихся картах (maze-A −0.271, room-B −0.112 vs #14).

---
**Пересборка:** `git checkout dc7f44e -- solution/src/ && ./compile.sh`

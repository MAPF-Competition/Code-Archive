[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #13 — `a48b735` «DEFAULT planner + HUNGARIAN_GREEDY scheduler»

Первый сабмит S-track формата (`planner=DEFAULT`, наш только scheduler). HUNGARIAN_GREEDY (`sw=3`, `threshold=300`): dense Hungarian на N<300, иначе fallback на greedy heap. Без катастрофических просадок.

---
**Пересборка:** `git checkout a48b735 -- solution/src/ && ./compile.sh`

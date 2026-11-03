[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #14 — `6fffb44` «DEFAULT planner + TOPK_HUNGARIAN_GREEDY scheduler» — **🏆 текущий лидер**

S-track. TOPK_HUNGARIAN_GREEDY (`sw=5`, `threshold=2000`, `k=100`): sparse Hungarian на N<2000 (M' = top-K=100 ближайших задач для каждого робота), fallback на greedy heap при N≥2000 с sw=5. ★ среди наших на rand-A (0.851). Total **6.411** — ведёт по нашему ranking.

---
**Пересборка:** `git checkout 6fffb44 -- solution/src/ && ./compile.sh`

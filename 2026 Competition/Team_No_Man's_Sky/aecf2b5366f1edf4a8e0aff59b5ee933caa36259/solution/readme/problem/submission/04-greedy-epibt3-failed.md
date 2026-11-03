[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #4 — `e6ba3f8` «GREEDY+EPIBT(3)» — **FAILED**

Первая попытка EPIBT planner (depth=3) + GREEDY scheduler. Упал на fulfill-C (exit code 1) — сработал ASSERT в EPIBT'е. Причина: `default_executor.cpp` оставлял сырые `counter`/`current_action`/`delay` после `plan_paths_default` (это unmodifiable file на сервере). Фикс пошёл в #6 через executor_dispatch.cpp reset.

---
**Пересборка:** `git checkout e6ba3f8 -- solution/src/ && ./compile.sh`

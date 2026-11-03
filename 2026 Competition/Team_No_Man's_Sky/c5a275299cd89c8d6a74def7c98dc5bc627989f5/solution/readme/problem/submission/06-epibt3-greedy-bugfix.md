[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #6 — `5476318` «EPIBT(3)+GREEDY bugfix»

EPIBT(3)+GREEDY + reset predicted_states в [`executor_dispatch.cpp`](../../../src/executor/executor_dispatch.cpp) (модифицируемом файле, в обход read-only `default_executor.cpp`). Прошёл все 11 карт без падений, но total худший — катастрофа на iron (10000 агентов, score 0.036). EPIBT(3) не годится для high-density.

---
**Пересборка:** `git checkout 5476318 -- solution/src/ && ./compile.sh`

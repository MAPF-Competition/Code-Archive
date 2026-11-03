[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #7 — `024d038` «EPIBTX_LNS(4)+GREEDY+GG»

Первая попытка с `guidance=ENABLE` + EPIBTX_LNS planner. Specialist по closed-картам (room/maze/fulfill-C), но коллапс на open + warehouse + iron — LNS-фаза съедает plan-time budget (100ms/step).

---
**Пересборка:** `git checkout 024d038 -- solution/src/ && ./compile.sh`

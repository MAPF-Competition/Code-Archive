[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #11 — `dfe5fcf` «MSEPIBTX(3)+GG v3 + edge6 cache»

То же что #10 + soft-contrast warehouse-guidance + precompute `forward_edges6` в `Graph` (один lookup вместо 12 cache-miss). ★ среди наших на orz (0.681) и room-A (0.998).

---
**Пересборка:** `git checkout dfe5fcf -- solution/src/ && ./compile.sh`

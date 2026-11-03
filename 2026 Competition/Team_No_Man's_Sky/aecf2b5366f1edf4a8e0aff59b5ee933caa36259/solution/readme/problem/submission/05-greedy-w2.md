[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #5 — `bfdff21` «greedy w=2»

GREEDY с `kMetricSourceWeight=2` — компромисс между w=5 и w=1. Лучший на room-A среди greedy-вариантов, но fulfill-B хуже обоих крайних. Подтверждает: w параметр немонотонный, нужен адаптивный по типу карты.

---
**Пересборка:** `git checkout bfdff21 -- solution/src/ && ./compile.sh`

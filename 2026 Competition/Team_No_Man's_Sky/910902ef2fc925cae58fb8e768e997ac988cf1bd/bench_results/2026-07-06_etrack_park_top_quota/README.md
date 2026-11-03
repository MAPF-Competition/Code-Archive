# E-track fleet-квота park_top_fraction (2026-07-06) — НЕГАТИВ на всех 7 картах

Сохранился только CSV последнего прогона (iron): logs/ мирорится с --delete на каждом
pull, а кампания шла серией из 7 прогонов — CSV предыдущих перезаписаны. ВСЕ числа
(finished + go_avg + stuck% по каждой ячейке) зафиксированы по ходу кампании в
solution/readme/executor/etrack_park_experiments.md (лог итераций v1/v2/v3)
и в solution/readme/executor/{baselines,results}.md §2026-07-06.
Фрейм E-track: planner/scheduler DEFAULT + PRIORITY_TPG + GG DISABLE, 10k тиков, real delay.

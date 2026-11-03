# PR DRAFT — execution-1: PRIORITY_TPG max_passes 2→4 (+7.29% dense)

Title (по статусу после TFOG-валидации):
- если win переносится: `[Submit] executor: PRIORITY_TPG max_passes 2→4 (+7.29% dense, executor dominant on fulfill) (execution-1)`
- если в работе: `[in process] executor: max_passes tuning (execution-1)`

## Статус: <положительный | в работе>  (заполнить после bt9dm7flx)

## Гипотеза / изменение
`PRIORITY_TPG.max_passes` (config.hpp:2363) — лимит fixpoint-проходов координации в `next_command`
(policy:1349-1416). Каждый проход даёт STOP'нутому агенту retry, когда выше-приоритетный освободил
клетку → `max_passes` = глубина резолвинга цепочек contention. Дефолт был **2** (занижен на
top-scheduler-фрейме). **Меняем дефолт 2→4.** Reversible: env `LORR_PRIORITY_TPG_MAX_PASSES`.

## Замеры (MSEPIBTX(3) mode=DEFAULT, TOPK_HUNGARIAN_GREEDY/BG, GG ENABLE, 10k, real delay)

**Baseline PRIORITY_TPG vs starter-kit DEFAULT executor (executor сам по себе — доминантный рычаг):**
- dense (честно, краш-ячейки искл.): **+11.38%** (rand +17.6%, room +4.8%, simple +7.6%, tunnel +9.9%, maze flat).
- fulfill: fulfill-A MSEPIBTX +9.1% / TFOG **+21.1%**; fulfill-B MSEPIBTX +34% / TFOG **+114.7%** (удвоение!).

**max_passes 2→4 (within-run, PRIORITY_TPG):**
- dense: mp2 57831 → mp4 62045/62079 = **+7.29%** (rand +11.3%), монотонно, воспроизведено. Плато на mp4.
- fulfill: mp4 нейтрал (fulfill-A −2.7% / fulfill-B +1.9% — в пределах fulfill ~5-8% шума).
- **TFOG dense валидация (mp2 vs mp4): <ВСТАВИТЬ из bt9dm7flx>**

## Вывод
<реальный плюс вне шума / в пределах шума / регресс — заполнить>. mp4 = sweet spot (плато; выше mp
только дороже на больших картах). Цена ~2× fixpoint-compute (executor <2% тика → беспл. на dense;
на fulfill ~8% wall, но cell завершается; follow-up idea#2 time-budgeted снимет fulfill-cost).

## Follow-up (execution-2+)
- Priority-weight sweep (age/dist/delay — не свипались на этом фрейме).
- Idea#2 time-budgeted convergence (exec_time_limit, policy:1232 не используется).

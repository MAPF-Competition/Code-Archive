# 36. SD-priority: порядок агентов по возрастанию дистанции до цели

Источник: MD-PIBT (arXiv:2603.23405, §lifelong pebble-motion, Fig. 5) — на
высоких плотностях «PIBT with SD priority surprisingly outperforms other
methods». SD = Shorter Distance: агенты сортируются по ВОЗРАСТАНИЮ дистанции
до текущей цели (ближние к цели строятся раньше). LET (longer elapsed time)
и дефолтные приоритеты там проигрывают при большом числе агентов.

## Почему это не закрытая ось

Закрыта ось порядка КАНДИДАТОВ (robot_desires внутри агента; EPIBTX4/ASTAR,
PR #24). Здесь — ось порядка АГЕНТОВ (`order`/`robot_power` в
`recompute_order_and_power`, `solution/src/planner/epibtx/epibtx.cpp`):
у нас порядок = power-based (priority rank + exponent + поля/модификаторы).
SD — другой сигнал: дистанция до цели вместо ранга приоритета.

## Что делать

1. Флаг (default-off, env через config) — режим сортировки order:
   `power` (текущий) | `sd` (asc smart_dist до цели) | смесь
   (power как major, SD как tie-break, или power×f(dist)).
2. Дешёвый A/B на dense-наборе (p64 t1, 10k, GG ENABLE, флагман-конфиг)
   EPIBTX_LNS: CONFIG vs SD. Смотреть Σ по группам (per-map бимодальность,
   dup-шум 7.6% — только суммы).
3. Если dense-плюс — fulfill-A/B (p4 t16): у fulfill уже есть
   PRIORITY_FIELD=PROGRAM (×10 на перекрёстках) — проверить совместимость
   (SD меняет базовый order, поле — множитель power; оба живут в
   recompute_order_and_power).

## Ожидание/риски

- Статья видела эффект на PM-модели при высокой плотности; на RM (наш трек)
  они это не проверяли — перенос не гарантирован.
- SD инвертирует нашу интуицию power-приоритетов (у нас дальние/застрявшие
  часто получают boost через stuck-механики) — возможен конфликт с
  stuck_signal/heatmap-приоритезацией: гнать с GG ENABLE и дефолт-стеком,
  чтобы увидеть чистый эффект поверх флагмана.
- Критерий: Σ dense вне шума (~1.5% noise floor) или явный негатив → закрыть
  ось со ссылкой на MD-PIBT.

# 48. Проверить на тест-системе: нужно ли maze priority field (и нарисованные поля вообще)

**Компонент:** planner (EPIBTX family) / guidance-файлы. **Статус:** ждёт eval-подтверждения.
**Приоритет:** P1 (дефолт шипнут БЕЗ доказанного dev-выигрыша — риск-айтем).

## Контекст (2026-07-10)

Пользователь нарисовал в GG-редакторе (слой "agent priority") поле для maze-32-32-2:
30 клеток с множителем 10 — [`solution/guidance_graphs/maze-32-32-2_priority.txt`](../../guidance_graphs/maze-32-32-2_priority.txt).
С этого дня оно **включено по дефолту**: `priority_field.type = ENABLE`
([config.hpp](../../src/utils/config.hpp), поиск `.priority_field`) → bridge грузит
`guidance_graphs/<map>_priority.txt`, затем PRIORITY-блок `<map>.txt`, иначе программный
построитель (= прежний PROGRAM-дефолт: warehouse перекрёстки ×100). Вне maze поведение
байт-в-байт со старым дефолтом.

**Dev-вердикт: В ПРЕДЕЛАХ ШУМА** (2 прогона maze-группы, EPIBTX −3.0% avg / EPIBTX_LNS
−1.0% avg при между-прогонном разбросе Σ 7-9%; в r2 field-LNS обогнал свой baseline +3.9%).
Разбор: [`planners/results.md`](../planners/results.md) (секция 2026-07-10) +
`bench_results/maze_priority_field_20260710/`. Улучшение НЕ доказано — дефолт включён
решением пользователя в расчёте на eval.

## Что сделать

1. **Eval A/B**: сабмит с полем (текущий main) vs идентичный коммит без поля (удалить
   `maze-32-32-2_priority.txt` ИЛИ флип `.type` обратно в `PROGRAM` — одна строка).
   Сравнить maze-A/maze-B score на тест-системе (там несколько прогонов усредняются —
   шум ниже dev-бенча).
2. Если eval не показывает плюс на maze — **откатить**: поле держать в репо как артефакт
   редактора, но дефолт вернуть `PROGRAM` (файлы игнорируются) или убрать файл из
   `guidance_graphs/`.
3. ~~Судьба fulfill-поля~~ РЕШЕНО 2026-07-10: fulfill остаётся на программном поле
   перекрёстки-only (рисунок 4023×100 = A −2.4%; зонный TEE = шум за 2 прогона, default
   возвращён в off; VSTRIP полосы = A −10.2%/B −4.5%). Разборы:
   `bench_results/{fulfill_priority_field,fulfill_tee,fulfill_vstrip}_20260710/`.

## Как проверить, что поле реально грузится

Бенч собирается с DEBUG-логами: в `logs/runs/run_maze-*.log` строка
`[straple_bridge] loaded agent priority field from 'solution/guidance_graphs/maze-32-32-2_priority.txt' (32x32)`.
На eval логов нет — гарантия только семантикой дефолта (ENABLE + файл в репо).

# Executor — результаты замеров

Выделенных executor-замеров пока нет (добавлять сюда по мере накопления).

Executor-наблюдения, полученные попутно:
- В STEP/SYNC_STEP режимах **PRIORITY_TPG выключен** (next_command_step_planner ставит GO всем,
  predict_resolve не зовётся; коллизии чистят head_conflict_guard + STEP_STALE_FLUSH) — см.
  [`../planners/results.md`](../planners/results.md) §«STEP-pipeline».
- Вердикты по executor-политикам (какие треш / Executor в STEP не нужен / TPG-executor'ы
  несовместимы) — в README и заметках проекта.

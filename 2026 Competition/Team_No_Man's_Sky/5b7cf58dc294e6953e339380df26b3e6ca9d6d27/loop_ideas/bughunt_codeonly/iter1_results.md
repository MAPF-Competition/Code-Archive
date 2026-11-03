# Bug/quality hunt — iteration 1 (code-only, no build)

Дата: 2026-06-20. Метод: мульти-агентный hunt (6 охотников по подсистемам:
executor / epibtx / msepibtx-tick / scheduler / environment / utils-bridge) →
каждый кандидат состязательно верифицирован 2 независимыми скептиками по
**реальному коду** (без сборки — false-positive особенно опасны). 10 находок
прошли 2/2. Сами фиксы потом ещё раз проверены 2 ревьюерами (compile +
behavior лензы) — all-clean.

## Пофикшено и закоммичено (8/10)

| commit | severity | что |
|---|---|---|
| `8c468240` | **HIGH bug** | `pepibtx`: `available_op_depth_per_thread_` зануляли в 0 вместо sentinel `-1` → gate `depth>limit` резал каждую операцию глубже WAIT → ВСЕ агенты forced WAIT. Бил селектируемый `PlannerType::PEPIBTX` (оба места конструкции зовут solve без clear). Фикс — init sentinel в ctor до `init_seed_desires()`. Флагман `PEPIBTX_LNS` (отд. класс) не затронут. |
| `ce25ce49` | perf | `exec`: мёртвый `std::vector<Action> wait_actions` в `PriorityTpgExecutor::predict_resolve` (hot-path флагмана) — per-call O(n) аллокация, нигде не читалась. |
| `78c027e3` | doc | `config`: 5 stale field-комментов рассинхронены с `kDefaults` (dist_compress_random_only, stuck_lambda/signal_mode/norm_mode/post_compress) — SHIP'ы флипнули дефолты, доки нет. |
| `625a1eeb` | cleanup | `sched`: write-only + неконсистентный `cur_score` в `TopkHungarian` (флагман) — нет потребителя, refine() решает по дельтам get_dist. Удалён член + 4 записи + seed-loop. |
| `b4ef4165` | logic | `hm`: `validate_blockpdb_against_exact` (диагностика, default-off) предполагала геом. блоки, но строит cluster-инстанс → бессмысленная статистика + latent OOB. Добавлен guard `cluster_mode_` как у sibling. |
| `fcd05bb0` | cleanup | `tflow`: мёртвое `total_iters_done_` (0 reads) удалено; drift-комменты `last_starts_` приведены в соответствие коду (drift НЕ триггерит rebuild). |

## Отложено (2/10) — реальные, но default-off + фикс рискован без сборки

### A. `tflow-offpath-cache-data-race` (UB, MEDIUM, default-off)
`TrafficFlow::get_off_path_penalty` пишет shared `mutable off_path_cache_[r][end_cell]`
(unordered_map insert) без синхронизации; в MT-портфеле PMSEPIBTX_LNS все потоки
делят singleton `get_traffic_flow()` → конкурентный insert в один map = UB.
- **Триггер:** только `tflow_off_path_lambda>0` (default 0) И threads>1. На submission не стреляет.
- **Почему не тронул:** кэш критичен по перфу (коммент hpp: без него ~12M HM-вызовов = 10-30s/план),
  так что удалять нельзя; корректный фикс — **per-thread кэш** (`[thread_idx][r]`,
  плюс прокидывание thread_idx через `get_smart_dist_IMPL`) или single-thread
  precompute. Это нетривиальная threading-правка, которую нельзя проверить без сборки.
- **TODO:** сделать кэш thread-indexed (по числу потоков портфеля), инвалидация — как сейчас в compute().

### B. `epibtx-lns-mt-score-delta-missing-obj-terms` (bug, LOW, default-off)
MT `chain_add_path`/`chain_remove_path` (pepibtx_lns2.cpp:276/320) копят только
базовый член `(dp[r][0]-dp[r][desired])*power`, а master `cur_score` через
`EPIBTX::update_score` добавляет ещё OBJ_FOLLOW (`LORR_EPIBTX_OBJ_FOLLOW_LAMBDA`)
и OBJ_ARRIVE (`LORR_EPIBTX_OBJ_ARRIVE_BONUS`). → MT LNS оптимизирует др. objective,
чем baseline.
- **Триггер:** только если один из лямбд != 0 (оба default 0) при PEPIBTX_LNS2. На submission не стреляет.
- **Почему не тронул:** корректный фикс — зеркалить telescoping-вклад обоих бонусов в overlay-контексте
  chain_*; рискованно вслепую (нужны pos_to_robot_/HM в overlay, byte-exact rollback). Guard
  (assert λ==0) сломал бы легитимный будущий sweep.
- **TODO:** либо зеркалить OBJ-члены в chain_add/remove, либо явный DEBUG_LOG-warning при λ>0+MT.

## Чисто (по докладам охотников)
async step worker races, EPIBTX MT optimistic protocol, partition/cluster PDB index math,
Hungarian JV (4 копии), BACKGROUND scheduler snapshot-isolation, bridge clamping,
parse_*_env — проверены, без находок выше порога.

# iter1 — per-tick reservation в EPIBTX: РЕАЛИЗОВАНО (ждёт A/B)

Дата: 2026-06-21. Реализован режим резервации по тикам внутри EPIBTX под
`config.planner.epibtx.reservation_mode` (uint32_t, default 0 = per-depth флагман,
1 = per-tick). Env `LORR_EPIBTX_RESERVATION_MODE`. Дизайн выверен 4-агентным
workflow (3 архитектора + синтез, верификация по коду) — синтез подтвердил все
ключевые решения. Полный план: вывод workflow wdp8okw3e.

## Diff (всё mode==0 = байт-в-байт; ветки только при reservation_mode_==1)
- **config.hpp**: поле `EpibtxConfig::reservation_mode` + kDefaults `=0` + LOG `resv_mode`.
- **config.cpp**: env `LORR_EPIBTX_RESERVATION_MODE` (parse_nonneg_uint_env) + LOG.
- **epibtx.hpp**: члены `reservation_mode_`, `action_cost_`, `time_slots_` (после used_pos).
- **epibtx.cpp**:
  - anon-namespace: `infer_action_cost(robots)` + шаблон `for_each_tick_reservation(...)`
    (порт EPIBTX_TICK::for_each_reservation; Matrix-accessor `()` вместо `[][]`).
  - `get_used`/`add_path`/`remove_path`: tick-ветка вверху, baseline-тело verbatim ниже.
    add/remove сохраняют ASSERT 314-317/320-323 (тот же инвариант, slot вместо depth).
  - `init_used_pos_edge_and_order`: tick → action_cost_=infer, time_slots_=depth×ac,
    assign_shape_fill(.., time_slots_); off → depth (без изменений).
  - оба ctor: кэш reservation_mode_; при ==1 force `multi_conflict_enabled_=false`,
    `bargaining_enabled_=false` (их undo-журнал depth-индексный).
  - `init_seed_desires`: обе лямбды (reserve_skipped_full, reserve_stuck_in_primitive_F)
    tick-aware (force-or-skip / same-resource-all-slots).
  - `clear()`: tick → пропуск cleanup_used_via_prev_paths + полный re-init через
    init_used_pos_edge_and_order (action_cost меняется boundary-to-boundary — verified
    primitive_duration=counter.maxCount per-tick state, 0 для FREE).
- **pepibtx_lns2.cpp**: solve_mt fallback на EPIBTX_LNS::solve при reservation_mode==1
  (его MT-chain линеаризует used_pos по фикс. cols=depth — несовместимо). Defensive,
  PEPIBTX_LNS2 не флагман и не в этом A/B.

## Byte-identical off (proof by construction)
reservation_mode default 0 → все ветки `if(reservation_mode_==1)` мимо; cols==depth;
clear() берёт else-recompute; ctor force-off пропущен (multi/bargaining и так default-off);
infer/for_each_tick_reservation зовутся только в tick-ветках. mode=0 ОБЯЗАН воспроизвести
HEAD (812/4189/51491) — это correctness-gate A/B.

## A/B (within-run, mode 0 = baseline)
`./scripts/run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 16 \
   --planners EPIBTX --guidances DISABLE --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,1`
Baseline EPIBTX d3 (guidance DISABLE, p16×t1, 10k): simple Σ8=812 / tunel Σ13=4189 / dense Σ8=51491.
Порог: dense <2.5% single-run = шум → если близко, 3-run median. Главная метрика finished.

## Out of scope iter1
collect_conflicts/build_multi_conflict tick-port (multi off), PEPIBTX_LNS2 MT-chain tick,
A*-fork (вариант 1 TODO — отдельный больший планер; делать если tick-модель окупится).

# rovnou Telemetry Schema

- `[Knobs]`: frozen config banner.
- `[ROVNOU:CTR]`: episode counters such as `supply_required`, `supply_processed`, `supply_admitted`, `supply_evicted`.
- `[ROVNOU:KPI]`: pipeline metrics `commit_cadence_ticks`, `staged_depth_p50`, `staged_depth_mean`, `admission_per_tick`, `empty_queue_ticks`.
- `[ROVNOU:TRACE]`: optional agent-tick trace.

Replay/testing schemas:

- delay event: `{tick, agent, duration}`.
- timed arena snapshot: `tick=N aI=loc:action_ticks_left:delay_ticks_left`.
- guide-turn P0 uses the existing `LORR_TRACE` JSONL envelope and adds two
  default-OFF diagnostic fields/events:
  - `layer=guide,event=path`: `{start, start_ori, goal, g, op_flow, vertex_flow, path}`.
    It is emitted only after guide/FW updates are committed for the window.
  - `layer=exec,event=tick` gains `act`, the current staged action (`-1` when
    empty). The offline reducer accepts only `cmd=GO,counter=0` rows whose
    staged action follows the newest applicable committed guide.
  - The exact reference orders `(forward + rotations, rotations, state_id)`;
    it therefore minimizes action ticks first and rotations second.
  - Detail CSV rows include current/exact forward, rotations and action ticks,
    plus `expanded`, `generated`, `peak_open`, `state_capacity`, and `exact_us`.
  - Summary counters separate eligible executor starts, action matches, unique
    guides, and accepted receipts so literal-path selection bias is visible.
  - `g`, `op_flow`, and `vertex_flow` describe the incumbent guide only. They
    are stratification covariates, not an exact-flow counterfactual: the trace
    intentionally does not serialize the dynamic full-map flow snapshot.

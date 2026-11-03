# Atlas 2026 Combined Controller

Atlas is the repository's standalone scheduler, planner, and executor for the
2026 lifelong multi-robot task-throughput problem. The final Atlas profile owns
all controller behavior under `atlas/` and has no runtime fallback to another
controller.

## Read first

1. [`RULES.md`](RULES.md) - executable 2026 task, action, geometry, delay, and
   scheduler/planner/executor boundaries.
2. [`plans/ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md`](plans/ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md)
   - active performance order and V1/V2 gates.
3. [`plans/ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md`](plans/ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md)
   - component interfaces and ownership.
4. [`plans/ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`](plans/ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md)
   - fixtures, arms, statistics, resource profiles, and invalidation rules.
5. [`../plans/active.md`](../plans/active.md) - current HEAD, completed nodes,
   KILLs, and next node.
6. [`plans/ATLAS_AUTONOMOUS_IMPLEMENTATION_PROMPT.md`](plans/ATLAS_AUTONOMOUS_IMPLEMENTATION_PROMPT.md)
   - approved autonomous worker prompt.

`RULES.md` controls correctness. The component contract controls APIs. The
measurement registry controls effect claims. The master plan controls execution
order. `plans/active.md` reports current progress but cannot weaken the other
contracts.

## Controller boundary

```text
planning window:
  predicted states -> scheduler -> guarded assignment patch
                   -> planner -> FW/CR/CCR/W rows
                   -> ingress -> staged spatial queues + temporal hints

execution tick:
  actual mid-action state + delay + staged front
                   -> executor -> GO/STOP
                   -> protected geometry/resolver
                   -> next observation and reconciliation
```

The planner chooses spatial actions and nominal temporal order. The executor
may re-time accepted work but never reroutes it. Motion actions require `d`
successful ticks and are committed after starting. Planner W is normally a
temporal hint; an explicitly staged W follows the protected one-tick behavior
documented in `RULES.md`.

## Evidence discipline

- `dp_fork` is the only scored development baseline.
- Effect claims use the registered remote same-binary paired harness.
- Both arms must resolve to the same input hash, map, agents, tasks, ticks, and
  delay seed.
- Missing inputs, fallback paths, stale `latest*` artifacts, deadline violations,
  identity mismatch, or open ledgers make the complete row `INVALID`.
- Only protected-simulator completed tasks declare a score effect.

## Development rules

- Read the repository `AGENTS.md` before editing.
- One task is one default-OFF mechanism and one gate.
- Write the relevant algorithm/constraint RED test before implementation.
- Complete the four-point knob set for new behavior.
- Do not edit protected framework, simulator, harness, or baseline sources.
- Do not call planned, staged, or commanded work executed before observation.
- Preserve surviving temporal claims across replanning; do not rebuild every
  robot's queue rank each window.

## Current campaign

The current status and next node are intentionally not duplicated here. Read
`../plans/active.md`, then verify its exact HEAD and evidence before starting.

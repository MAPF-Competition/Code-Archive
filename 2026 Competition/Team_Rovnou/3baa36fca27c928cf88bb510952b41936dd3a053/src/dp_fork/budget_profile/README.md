# dp_fork budget profile

This tool converts existing `LORR_PROF=1` receipts into deterministic JSON and
static HTML. It does not run the planner and does not infer score improvements.

## Run

```bash
PYTHONDONTWRITEBYTECODE=1 python3 \
  src/dp_fork/budget_profile/budget_profile.py \
  --manifest /path/to/manifest.json \
  --output-dir /path/to/output
```

The command writes `budget_profile.json` and `budget_profile.html`. Standard
output is limited to the two output paths.

## Canonical box campaign

`run_box_profile.sh` runs the eight registered local proxies sequentially with
one executable. The horizon is intentionally fixed at 3000 ticks; it is not a
command-line option. Sequential execution prevents iron's parallel guide A*
from contaminating another map's wall-time receipt.

```bash
bash src/dp_fork/budget_profile/run_box_profile.sh --print-plan
bash src/dp_fork/budget_profile/run_box_profile.sh \
  --binary /path/to/frozen/lifelong \
  --project-root /path/to/LORR26 \
  --output-dir /path/to/new-empty-output
```

The runner records the binary SHA, host, kernel, compiler, and start time. It
checks the binary SHA again after all eight maps and refuses a log without a
planner `PROF_TICK` receipt. The output directory must be empty so an older run
cannot be silently mixed into a new report.

## Manifest

All paths are resolved relative to the manifest. Absolute paths are accepted.
`result` and `time` are optional. `hidden` is optional because unknown hidden
dimensions must not be guessed.

```json
{
  "schema_version": 1,
  "title": "box profile",
  "window_ms": 1000,
  "source": {
    "commit": "0123456",
    "host": "m6a.8xlarge",
    "ticks": 3000
  },
  "comparison": {
    "horizon": 3000,
    "required_instances": ["room_150"]
  },
  "instances": [
    {
      "name": "room_150",
      "log": "room.log",
      "result": "room.json",
      "time": "room.time",
      "local": {"agents": 150, "cells": 4096, "horizon": 3000}
    }
  ]
}
```

When `comparison` is present, generation fails unless the measured instance
set exactly matches `required_instances` and every local horizon equals the
comparison horizon. This prevents the previous 3000/300/50-tick mixed report
from being presented as a cross-map comparison.

Optional `width`, `height`, and `walkable` fields may be added to each `local`
or `hidden` scale. The HTML then reports map dimensions and blocked-cell share.

For effect comparisons, every instance in one manifest must come from the same
binary and comparable run settings. A mixed historical manifest is valid only
for parser and bottleneck diagnostics and must say so in `source.provenance`.

## Receipts

The parser consumes the repository's existing contracts:

- `[PROF_TICK]`: scheduler, planner, executor, guide A*, Frank-Wolfe, rollout,
  and all other timed phases.
- `[PROF_COUNTER]`: guide demand/supply and future counters without a parser
  change.
- `[PROF_PROCESS]`: process RSS fallback.
- `[Knobs]`: exact runtime configuration.
- Result JSON: tasks and planner/scheduler errors.
- GNU time output: CPU percentage, wall time, and peak RSS.

The planning-window utilization is `scheduler average + planner average`.
Executor time is displayed separately because it is not part of that sum.

## Regimes

Named thresholds live in `budget_profile.py`; the report keeps deadline state
and the dominant phase separate.

| Regime | Measured shape | A* / flow / SA policy |
| --- | --- | --- |
| `headroom` | Window use below 25% | A* and SA may expand; flow supplies candidates |
| `frank-wolfe-bound` | Frank-Wolfe is at least 50% of planner wall | Optimize or cap flow before adding SA |
| `guide-astar-bound` | Guide A* is at least 50% of planner wall | Only bounded/cached A*; do not add global search |
| `portfolio-search-bound` | Restart/anneal portfolio is at least 50% of planner wall | Measure executor realization before adding candidates |
| `scheduler-bound` | Scheduler p95 is at least 40% of the window | Fix scheduling before planner expansion |
| `mixed-bound` | No single measured phase dominates | Add probes and allocate by measured marginal gain |

Hidden/local ratios are reported as workload ratios only. The tool deliberately
does not emit a predicted runtime because agent, cell, and horizon scaling are
not linear. Shipping still requires a same-binary ABBA measurement.

## Tests

```bash
PYTHONDONTWRITEBYTECODE=1 python3 \
  src/dp_fork/budget_profile/tests/budget_profile_tool_test.py
```

The contract tests cover parsing, validation, percentiles, regime selection,
search policy, JSON determinism, atomic output, HTML escaping, and theme-only
color/font styling.

# Experiment: TFLOW Fulfill Screen 2026-06-04

## Source

- `research_20260604_tflow_fulfill.md`, pruned from the current tree

## Question

Can TFLOW guidance improve fulfill-B throughput on the current EPIBTX fulfill
stack?

## Setup

Fulfill-B, `EPIBTX(3)`, `TOPK_HUNGARIAN_GREEDY`, guidance disabled,
`PRIORITY_TPG`, `parallel 1`, `threads 30`.

## Result

| Cell | Finished |
|---|---:|
| baseline a | `38341` |
| baseline b | `41882` |
| baseline c | `43723` |
| mode4 lambda 1 | `39893` |
| mode4 lambda 2 | `40708` |
| mode4 lambda 3 | `41229` |

## Decision

Inconclusive. Baseline noise was around `±7%`, larger than the expected TFLOW
effect. Treat the result as a methodology finding, not as a TFLOW win/loss.

## Next Check

Use paired baseline/variant ordering and cheaper plain-EPIBTX screens before
validating with LNS and STEP timing.

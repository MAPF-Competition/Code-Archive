# Map Family: Warehouse Fulfill

## Status

- Status: active problem family
- Evidence: `research_20260604_tflow_fulfill.md` pruned source,
  `solution/research/ideas/map_warehouse.md`

Warehouse fulfill remains the main place where routing, scheduler, guidance,
and timing interact. Current June TFLOW evidence is inconclusive because the
baseline noise floor exceeded expected effect size.

## Current Config Context

The current code default is `EPIBTX + STEP`, not the May PMSEPIBTX flagship.
Therefore May warehouse roadmap items should be re-ranked for current EPIBTX.

## Current TFLOW Evidence

Fulfill-B wave 1:

| Cell | Finished |
|---|---:|
| baseline replicas | `38341`, `41882`, `43723` |
| mode4 lambda 1 | `39893` |
| mode4 lambda 2 | `40708` |
| mode4 lambda 3 | `41229` |

Decision: inconclusive, methodology paused.

## Next Checks

- Paired plain-EPIBTX TFLOW screen before LNS/STEP validation.
- Revalidate scheduler source weight and guidance claims against current
  defaults.
- Avoid interpreting local fulfill-B absolute tasks as eval-score equivalent.

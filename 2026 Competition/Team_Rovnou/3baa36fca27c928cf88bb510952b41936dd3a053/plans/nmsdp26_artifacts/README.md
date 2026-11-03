# NMSDP26 R0 evidence receipt

Status: R0 evidence and artifact freeze complete. R1 has not started.

This directory freezes the inputs required by
`plans/NMSDP26_DETAILED_IMPLEMENTATION_PLAN.md` section 4. A missing file or a
digest mismatch invalidates the receipt and blocks every later NMSDP26 node.

## Frozen inputs

| File | Role | Provenance |
|---|---|---|
| `RESULT.md` | Formal A0 target-boundary deterministic-twin receipt | Commit `0670e10`; room, delay seed 3, target timestep 300 |
| `lorr_a0_0670e10_c7i_20260720.tar.gz` | Raw archive referenced by the formal receipt | Same formal campaign as `RESULT.md` |
| `a0_oracle_seed3_summary.tsv` | Early A0 candidate calibration | Calibration artifact only; prohibited as an effect claim |
| `budget_profile.json` | Eight-map `dp_fork` 3000-tick budget receipt | Source used by the parent NMSDP26 plan |
| `nms_sample_budget_profile.html` | Canonical NMS 2024 five-class, 3000-tick profile | Source used by the parent NMSDP26 plan |
| `r2_screening_fd62b94_20260720.md` | Frozen copy of the first R2 single-boundary screening receipt | Campaign on commit `fd62b94`, 2026-07-20; formally INVALID |

`SHA256SUMS` records the complete expected digest for every frozen input.

## Receipt card

- Immutable target-boundary twin determinism: 96/96 PASS.
- Production candidate: 110 final tasks and completion area 5,943.
- Candidate 239: 108 final tasks and completion area 5,828.
- Candidate 239 is a mandatory negative control, not a winner or admission
  target.
- The 96 runs repeat one future stream. They prove reproducibility, not an
  independent performance distribution.
- The early seed-3 TSV is retained only to diagnose the inverted M7 signal. It
  must not support an uplift or ship claim.

## R2 screening status (2026-07-20)

The first single-boundary race screening (commit `fd62b94`) is frozen here as
`r2_screening_fd62b94_20260720.md`. Its formal verdict is INVALID / NO SHIP
CLAIM for four independently sufficient reasons: 505-tick truncation instead
of official terminal throughput, calibration ranked on t=490 `inferred_tasks`
instead of official `numTaskFinished`, negative control 239 winning both
calibration and holdout (the preregistered calibration-failure clause), and
5/192 candidate-pool digest mismatches (the A/A byte gate failed). A valid R2
requires official episode-terminal `numTaskFinished` wiring and
byte-reproducible candidate generation first. The run's only carried-forward
observation is nonzero single-boundary hindsight headroom; it supports no
selector or throughput claim.

## Determinism and observer policy

- Require byte equality only for deterministic fixtures and the
  `a0_fixed_work` twin.
- Do not require byte equality from the wall-bounded production planner.
  Production observation instead requires a canonical semantic decision
  receipt and an A/A score distribution within its calibrated noise floor.
- Trace-on scores are diagnostic only and cannot support an effect claim.
- No NMSDP26 throughput, selector-headroom, ranker, admission, or production
  behavior claim is established by R0.

## Verification

From this directory, run:

```sh
shasum -a 256 -c SHA256SUMS
```

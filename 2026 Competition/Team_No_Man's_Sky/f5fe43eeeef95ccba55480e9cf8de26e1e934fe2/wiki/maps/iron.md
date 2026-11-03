# Map Family: Iron

## Historical Root Cause

- Status: historical root cause, needs current-code recheck before new edits
- Evidence: `solution/research/MASTER_RESEARCH.md`,
  `solution/research/iron_root_cause.md`,
  `solution/research/heuristic_matrix_deep.md`

May research identified iron failures as a heuristic matrix / disconnected
component problem. The key idea was that ALT landmark selection could get stuck
in a small component and produce poor distance signal on the main component.

## Current Rule

Do not solve iron by map-specific planner dispatch unless the project policy is
explicitly changed. See
`../../solution/research/feedback_no_hybrid_planner.md`.

## Current Unknown

The May diagnosis was built around PMSEPIBTX-era failures. Current default is
EPIBTX STEP. The root cause may still matter, but current iron behavior should
be re-measured before changing defaults.

## Next Check

Reproduce iron behavior on the current branch through `scripts/run_remote.sh`
only. Then classify the result as HM, guidance, scheduler, executor, or timing.

# Changed Files

## `/server/first strategy.md`

Updated the canonical strategy document from a heap-first roadmap to a generalization-first roadmap.

Key changes:

- public examples are now smoke/regression tests, not training data
- Phase 1 results and lessons are reflected directly
- measurement-only Phase 2 is rejected as a main algorithm-development step
- conservative structural improvement is now the next code phase
- sparse global greedy is deferred to a later controlled experiment

## `trials/2026-05-14_055931_UTC_first-strategy-phase1/first_strategy.md`

Updated the repo-local strategy copy to match the canonical strategy document so future trial prompts reference the corrected plan.

## `trials/2026-05-14_115147_UTC_first-strategy-phase2-strategy-revision/strategy_revision.md`

Added the Phase 2 decision record explaining why the strategy was revised and how future scheduler changes should be validated against overfit.

## Code Changes

None.

Phase 2 deliberately does not modify scheduler code.

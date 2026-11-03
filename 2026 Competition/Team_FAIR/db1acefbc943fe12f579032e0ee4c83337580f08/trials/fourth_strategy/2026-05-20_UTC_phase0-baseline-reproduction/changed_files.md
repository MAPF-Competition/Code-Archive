# Phase 0 Changed Files

## Code

No scheduler code changes.

## Trial Docs

- `trials/fourth_strategy/2026-05-20_UTC_phase0-baseline-reproduction/*`
  records the baseline reproduction protocol and results.

## Verification

- `./compile.sh`
- sequential acceptance matrix from `validation_protocol.md`
- sequential stress/trend matrix from `validation_protocol.md`

## Result Notes

- Acceptance primary total: `2564`
- Stress/trend primary total: `2533`
- All hard-fail fields were zero in both matrices.
- `fulfill_1000` is wall-clock sensitive and should be compared only against a
  same-protocol local baseline.

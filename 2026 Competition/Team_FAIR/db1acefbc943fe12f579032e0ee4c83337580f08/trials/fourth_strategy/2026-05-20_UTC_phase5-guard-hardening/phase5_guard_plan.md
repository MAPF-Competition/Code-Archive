# Phase 5 Guard Hardening

Date: 2026-05-20

## Purpose

Phase 4 is a kept candidate because dense-start coverage improved
`fulfill_1000` and the primary total. Phase 5 checks whether that candidate is
safe enough to freeze as the fourth-strategy base.

This phase should not add auction or broad matching. It should only change
source if communication guards or sentinel repeats show a clear, causal
regression from the Phase 4 dense-start profile.

## Validation Focus

- communication guards:
  - `maze-example_40 -s 1000 -t 250 -c 3 -d 3`
  - `iron-example_10000 -s 500 -t 250 -c 3 -d 3`
- sentinels:
  - repeated `room_1000`
  - repeated `random_1000`
- activation audit:
  - dense-start profile should remain inactive on small/open sentinels
  - dense-start profile may activate briefly on high-free/high-task starts only

## Decision Rule

Keep Phase 4 unchanged if:

- hard-fail fields stay zero
- `maze_t250` does not collapse
- `iron_t250` stays above the strategic floor
- repeated `room_1000` and `random_1000` do not show a causal dense-profile
  regression

Tighten or revert Phase 4 only if diagnostics show dense-start activation is
causing guard-map damage.

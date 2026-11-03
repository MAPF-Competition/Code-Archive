# Experiment: Dense Capstone Ablation

## Source

- `loop_ideas/CAPSTONE_ablation.md` (pruned `2026-06-07`, recoverable from git)
- Related loop index:
  [loop_ideas_history.md](loop_ideas_history.md)

## Setup

Dense SYNC, 3-run median. Scenarios: maze-A/B, room-A/B, rand-A/C. Tested
compression on/off and robot power exponent settings.

## Result

| Config | Dense Sum | Delta |
|---|---:|---:|
| original | `20271` | `+0.0%` |
| compression only | `21085` | `+4.0%` |
| exponent only | `20551` | `+1.4%` |
| compression + exponent | `21227` | `+4.7%` |

## Finding

The two changes stack positively but sub-additively. Gains were gated to avoid
warehouse/city/game/iron/orz regressions.

## Next Check

When porting this result to current defaults, verify that the same gates still
protect non-dense families.

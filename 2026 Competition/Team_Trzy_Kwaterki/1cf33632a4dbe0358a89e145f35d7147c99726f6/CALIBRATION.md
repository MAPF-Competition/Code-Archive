# Farm calibration & evaluation baseline

This repo's `example_problems/*` includes **calibrated proxy configs** so every eval map
can be run reproducibly on the farm and scored against **our own best**, not the noisy
external leaderboard. Driven by the `rr` runner (lives at `../rr`, see CLAUDE.md).

## Why calibrate
The farm runs the planner on 4–8 OMP threads; eval runs on ~30. For the *same* scenario
eval completes more, so a proxy tuned to hit the eval number at 8 threads is *easier*
than eval's real scenario. We therefore tune each proxy to land **at or slightly below**
our eval result (pessimistic, ratio ~0.9–1.0) — honest under-promise, not false comfort.
(Exception: farm *overscores* orz — congestion timing is thread-sensitive.)

## How the configs are built (deterministic, reproducible)
`rr/genconfig.py` generates legal scenarios: agents sampled from the **largest connected
component** only (stranded cells crash A*); for warehouse (>main-component agents) the real
placement is reused (`--reuse-agents`) with goals restricted to the reachable region.
Difficulty levers, in order of control: **agent head-count** (dominant) → **task waypoints**
(longer tours = fewer completions) → **delay rate** (pDelay). Calibrated per map below.

## Scoring model
- **Primary:** our virtual-best on each map's *canonical config* (this repo's frozen files).
  A run scores `tasks / our_vbest`; 1.0 ties our record, >1 improved, <1 regressed.
  Configs are content-hashed (problem+task+agent bytes) so a recalibration never collides
  with an old scenario's best.
- **Secondary (reference):** the eval leaderboard — full virtual best, our eval virtual
  best, and our latest submission, per track (Combined / Execution / Scheduler), built
  deterministically from the scraped `all_submissions` snapshot (`rr vbest`).

## Calibrated maps (farm virtual-best vs our eval vbest)
| map | agents | ticks | config | farm vbest | our eval vbest | farm/eval |
|---|---|---|---|---|---|---|
| iron | 10000 | 60000 | iron-real_10000.json | 33043 | 32903 | 1.00× |
| orz | 4000 | 40000 | orz-real_4000.json | 9205 | 8134 | 1.13× |
| bos | 2000 | 10000 | bos-cal_2000.json | 8576 | 9110 | 0.94× |
| rand-A | 1500 | 25000 | rand-cal_1500.json | 9868 | 10602 | 0.93× |
| fulfill-A | 10000 | 30000 | fulfill-calA_10000.json | 7714 | 11903 | 0.65× |
| fulfill-B | 5000 | 20000 | fulfill-cal_5000.json | 54088 | 51574 | 1.05× |
| fulfill-C | 10000 | 25000 | fulfill-calC_10000.json | 11176 | 12896 | 0.87× |
| room-A | 200 | 3000 | room_200.json | 417 | 489 | 0.85× |
| room-B | 200 | 10000 | room_200.json | 665 | 579 | 1.15× |
| maze-A | 50 | 5000 | maze-cal_50.json | 102 | 138 | 0.74× |
| maze-B | 50 | 4000 | maze-calB_50.json | 148 | 168 | 0.88× |

Baselines above were produced on `exec-tfog-v7-gate` (binary at calibration time);
`main` is `exec-tfog-v7-orzclose` (3b1dfc2, the best-scoring Combined sub, 6.789),
one orz commit ahead — re-run on main to refresh baselines exactly.

## Reproduce
```
../bin/rr run <map>        # build-if-needed, launch on farm, finalize (viz+stats) locally
../bin/rr vbest            # refresh scoring (scrape leaderboard + our submissions)
../bin/rr serve            # dashboard: per-map baseline + per-track eval
```

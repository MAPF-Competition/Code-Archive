# Scheduler candidate — handoff (v5: scale-fix + reassignment)

Scheduler-track candidate. Isolated worktree, separate from the concurrent Codex
repos. Base `c1b7cf4` (exact upstream-default scheduler). Only participant-
modifiable files change; the default planner / executor / entry are untouched.

## What it does (four layers over the default per-agent greedy)

1. **Default bookkeeping discipline → zero schedule errors by construction.**
   Persistent free-agent / free-task sets, updated incrementally; only free (and
   reassignable) agents are written.

2. **Global cheapest-first matching** over candidate (agent, task) edges (chained
   obstacle-aware `get_h` cost, the same makespan the default uses), with adaptive
   full-scan / bucketed candidates and a wall-clock guard.

3. **Adaptive congestion cost** (`SOTA_CONG_K=0.5`). Observed per-region **stall
   fraction** (working agents that did not move since the last call / present),
   density-immune, EWMA-smoothed. Applied as a **route-integral** (region-grid
   Bresenham) for small free-agent bursts, but a **cheap scalar** for big bursts —
   the per-edge line-integral was O(region-path) and at iron@10000 it made the
   steady-state call assign 13/585 agents in 143ms (budget overrun) → throughput
   collapse. The scalar fixes that (585/585 in 71ms) and is the iron lever:
   **iron +91% at the tight 115ms budget**.

4. **Dynamic reassignment** (`SOTA_REASSIGN=1`, the dominant lever per GRAND /
   the 2024 LoRR winner, +37-44% reported). LoRR permits moving an agent to a
   different task until it reaches its first errand, so each step we re-pool the
   not-yet-started agents (`idx_next_loc==0`), release their held tasks into the
   candidate pool, and re-solve. Two guards make it clean:
   - **Anti-race distance guard** — the scheduler thread runs *while agents move*,
     so an agent near its first errand opens its task by validation time → firewall
     rejection. We skip agents within `~time_limit/50 + 8` cells of their errand
     (scaled to the compute window). This takes schedule errors from ~1100 to **0**
     at both budgets while keeping the gain.
   - **Budget-scaled fleet gate** — the re-pool scan is O(n) and grows the matching;
     a big fleet at a tight budget would eat the budget and truncate even the free
     matching. Reassign only when `n ≤ time_limit*12`; big fleets (iron, tight
     fulfilment) fall back to the fast free-only path.
   Hysteresis is off (discouraging swaps loses the gain; the firewall-safe distance
   guard is what prevents thrashing/errors).

## Validation (representative, both official-budget extremes)

Scaled instances (`gen_scaled.py`, connected-component starts), 6 seeds, compared
to the default at the same scale, at **tl=250 (tight, ~115ms scheduler — the
official min-comm floor where prior candidates silently lost) AND tl=5000
(generous, ~2.5s)**. The tight regime is the one the earlier benches missed.

### Result vs default, 6 seeds, **zero schedule errors at both budgets**

| | tl=250 (tight) | tl=5000 (generous) |
| --- | ---: | ---: |
| iron | **+91.6%** | **+32.9%** |
| room | +20.5% | +7.5% |
| random | +16.4% | +6.7% |
| city | +16.0% | +11.2% |
| maze | +5.7% | +5.2% |
| game | −4.0% | +9.0% |
| fulfilment | −4.4% | +5.1% |

At the generous budget **all 7 families win**; at the tight budget 5/7 win large
(iron/room/random/city), with game/fulfilment falling to the free-only path
(small loss). Net strongly positive across the official budget range.

## Honest scope

A large, clean improvement over the default scheduler (and over our earlier
4.116). Expected to beat default's 4.25 by a clear margin. It is **not** a promise
of 5.87 — the dominant levers (warmup-truncation fix + reassignment) are the ones
the literature/winners use, but the official denominator is a hidden global best.

## Build & knobs

```bash
cmake -B build ./ -DCMAKE_BUILD_TYPE=Release && make -C build -j
./build/lifelong --inputFile <in.json> -o out.json -t <minComm>   # candidate
SCHED_SOTA=default ./build/lifelong ...                            # default A/B
bash scripts/val3.sh                                              # 7-family x 2-budget validation
```
Knobs (env): `SOTA_REASSIGN`, `SOTA_REASSIGN_MIN_DIST`, `SOTA_REASSIGN_MAX`,
`SOTA_CONG_K`, `SOTA_CONG_ROUTE_MAX`, `SOTA_TURN_W`, `SOTA_K_BIG`.

Submit: push the branch; on the website Track = **Scheduling**, ubuntu:jammy, CPU,
Python components **unchecked**.

# Lookahead scheduler — data analysis (results lens)

Reviewer-facing report. Every number is traced to a CSV in
`solution/readme/scheduler/loop/`. The "planner type" column carries the env
label (e.g. `topk_hungarian_lookahead_pct=20`). Map groups follow the project
convention used in `/test`: **simple** (simple-1..8), **tunnel** (tunnel-2..28
even), **maze-A/B+room-A/B+rand-A/B/C/D** (maze-A/B + rand-A..D + room-A/B). All runs threads=1.

Scripts used: `analysis/_analyze.py` (loader/grouping helpers). Commands are
reproducible from the loop dir with `python3`.

---

## TL;DR

1. **The bottleneck is congestion, and lookahead does not touch it.**
   `motion.congestion_share_of_wait` is **0.90–0.985 on every non-room map**
   and lookahead moves it by **mean |Δ| = 0.0038, max 0.0156** (essentially
   zero). The scheduler is not where the throughput is lost on congested maps —
   wait is ~93% congestion regardless of assignment policy.
2. **What lookahead actually does is cut task *service latency*, not motion.**
   The single strongest correlate of the per-map gain is the change in
   `scheduler.avg_service_ticks`: **corr(Δservice_ticks, gain%) = −0.612**.
   Where lookahead helps, time-from-release-to-pickup drops (rand-C −6.7%,
   rand-A −6.7%, tunnel-16 −17.2%) and `tasks_per_agent` rises in lockstep.
3. **The +5.6% is real in sign but carried by two maps.** rand-C alone is
   **63.2%** of the entire aggregate gain and rand-A another **17.8%** —
   together **81%**. Only **rand-C** has its 3-rep pct20 distribution cleanly
   separate from its pct0 distribution. Every other "driver" overlaps.
4. **Robustness band is +2.8% … +5.9%**, not a clean +5.6%. Rep-matched
   aggregate deltas are +2.83 / +4.61 / +5.94%; the headline median (+5.6%)
   sits at the top of that band because two low baseline reps on rand-C inflate it.
5. **room loses because it is the one low-congestion regime.** room-A/B are the
   only maps with `congestion_share` ≈ 0.44/0.52 (vs 0.9+ everywhere). There
   lookahead's task-claiming *starves* free robots: at pct=100 room-A finished
   1424→1125 (**−21%**) while `avg_service_ticks` 1011→1598 (**+58%**) and
   `tasks_per_agent` 7.12→5.62.
6. **The fulfill-A "K=1000 = −1.4% regression" is not robust** — single-run,
   inside the noise band (the two K=0 baselines themselves differ 9702 vs 9737).

---

## 1. Baseline landscape (what we are optimizing into)

From `lookahead_adaptive_pct_freetasks.csv`, pct=0 rows (single run each):

| group | maps | agents | `congestion_share` | `idle_agent_share` | `avg_service_ticks` |
|---|---|--:|--:|--:|--:|
| simple | 1..8 | 1–8 | 0.65–0.96 | 0.003–0.061 | 316–3684 |
| tunnel | 2..28 | 2–28 | 0.83–0.985 | 0.001–0.10 | 149–∞ (tunnel-28=0) |
| maze | A,B | 50 | 0.978–0.984 | 0.008–0.026 | 814–1484 |
| rand | A..D | 1500 | 0.908–0.917 | 0.002–0.032 | 1117–2323 |
| room | A,B | 200 | **0.435–0.517** | 0.005–0.014 | 1012–2297 |

`scheduler.reassignment_rate = 0.0000` on **every** row → in these builds
`SCHEDULER_ENABLE_REASSIGN` is off (`scheduler_dispatch.cpp:152-158`), so once a
task is `is_taken` it stays with its owner. Idle share is tiny everywhere
(≤6%), so the scheduler is not leaving robots literally unassigned — robots are
busy but *slow* (high service ticks), consistent with the congestion-bound
regime.

Congestion ranking (median rep, pct0; bar = `congestion_share`×40):

```
room-B   ag=200  cong=0.435  #################      <- outliers
room-A   ag=200  cong=0.517  ####################
simple-1 ag=1    cong=0.664  ##########################
...
rand-A   ag=1500 cong=0.908  ####################################
rand-C   ag=1500 cong=0.917  ####################################
maze-B   ag=50   cong=0.984  #######################################
tunnel-28 ag=28  cong=0.985  #######################################
```

**room is the only regime where wait is not dominated by congestion** (~50% of
its wait is something else — structural detour/door-blocking in the room
topology). This single fact explains the room↔rand asymmetry below.

---

## 2. Is the +5.6% robust? (confirm_medians, 3 reps × {pct0, pct15, pct20})

`lookahead_confirm_medians.csv`. Group totals of per-scenario **medians**
reproduce `lookahead_FINAL.md` exactly:

| group | med pct0 | med pct15 | Δ15 | med pct20 | Δ20 |
|---|--:|--:|--:|--:|--:|
| simple | 832 | 838 | +0.7% | 837 | +0.6% |
| tunnel | 4176 | 4256 | +1.9% | 4426 | +6.0% |
| maze-A/B+room-A/B+rand-A/B/C/D | 35540 | 36267 | +2.0% | 37562 | +5.7% |
| **TOTAL** | **40548** | 41361 | +2.0% | **42825** | **+5.6%** |

### 2a. The gain is concentrated, not broad

Absolute median contribution to the +2277-task aggregate gain (pct20−pct0):

| map | Δ tasks | (pct0→pct20) | rel | **share of total gain** |
|---|--:|---|--:|--:|
| rand-C | +1439 | 10955→12394 | +13.1% | **+63.2%** |
| rand-A | +406 | 7975→8381 | +5.1% | **+17.8%** |
| maze-B | +109 | 608→717 | +17.9% | +4.8% |
| tunnel-16 | +99 | 349→448 | +28.4% | +4.3% |
| … rest | each ≤ +48 | | | |
| room-A | −25 | 1466→1441 | −1.7% | −1.1% |

**rand-C + rand-A = 81.0% of the entire result.** The eye-catching headline
drivers (maze-B +17.9%, tunnel-16 +28.4%) are <5% of the gain each and live on
the two noisiest maps (see §3).

### 2b. Distribution-separation test (the honest robustness check)

For each "driver", does the pct20 3-rep set clear the pct0 3-rep set?

| map | pct0 reps | pct20 reps | min(p20) vs max(p0) | separated? |
|---|---|---|---|---|
| **rand-C** | 10955/11793/10451 | 11947/12394/12515 | 11947 > 11793 | **YES** |
| rand-A | 8230/7563/7975 | 8095/8525/8381 | 8095 < 8230 | no (overlap) |
| rand-B | 5082/5118/4995 | 5254/5130/5019 | 5019 < 5118 | no |
| rand-D | 8344/8199/8360 | 8357/8358/8015 | 8015 < 8360 | no |
| maze-B | 709/608/594 | 717/665/777 | 665 < 709 | no |
| room-A | 1542/1463/1466 | 1441/1469/1399 | 1399 < 1542 | no |
| tunnel-16 | 305/349/451 | 448/402/449 | 402 < 451 | no |

**Only rand-C separates.** Note rand-A actually peaks at **pct=15** (mean 8758)
not pct=20 (mean 8334) — the chosen pct=20 is slightly past rand-A's optimum.

### 2c. Aggregate band under different aggregators

| aggregator | total pct0 | total pct20 | Δ |
|---|--:|--:|--:|
| WORST rep (min) | 39179 | 41071 | +4.83% |
| MEDIAN | 40548 | 42825 | **+5.62%** |
| BEST rep (max) | 42158 | 43413 | +2.98% |
| rep-matched rep1 | 40966 | 42126 | +2.83% |
| rep-matched rep2 | 40856 | 42740 | +4.61% |
| rep-matched rep3 | 40063 | 42443 | +5.94% |

The honest read: **+2.8% to +5.9%, central ≈ +4.5%**. The median-of-medians
+5.6% is at the optimistic edge because two low rand-C baseline reps (10955,
10451) deflate the denominator. BEST-rep is only +2.98% (a high baseline rep on
rand-C eats most of the headroom). **pct=15 is more conservative** (rep-matched
mean +1.76%, worst-case-agg +2.21%) but loses the rand-C jump.

### 2d. Cross-run sanity on rand-C (the load-bearing map)

rand-C across all independent runs in the loop:

- baselines (pct0/k0): 11950, 11620, 11683, 12454, confirm{10955,11793,10451}
- pct=20: 14069 (adaptive), 12756/12782 (queue qd1/qd2), 13612 (offset ow1),
  confirm{11947,12394,12515}

pct20 clusters ~12400–14100, baseline ~10500–12500 with one baseline outlier at
12454 nearly touching the pct20 confirm median. Fair cross-run estimate ≈
pct20 mean 13000 vs baseline mean 11700 ≈ **+11%** on rand-C — **consistently
positive in sign across 7+ runs**, but the specific confirm-CSV +13.1% is on the
lucky side of its own baseline. This is the solid core of the whole result.

---

## 3. High-variance / unreliable maps

CV of the 3 pct0 reps (`pstdev/mean`):

| map | CV% | reps | spread |
|---|--:|---|--:|
| **tunnel-16** | 16.6% | 305/349/451 | 146 |
| simple-5 | 9.3% | 139/132/111 | 28 |
| tunnel-24 | 8.8% | 245/213/199 | 46 |
| **maze-B** | 8.0% | 709/608/594 | 115 |

Small-agent maps (tunnel-16 = 16 agents, maze-B = 50, simple-5 = 5) are
**run-to-run unstable**: a single deadlock cascade swings finished by 20–48%.
The single-run `lookahead_adaptive_pct_freetasks.csv` makes this vivid — same
config, per-map swings of tunnel-14 −32.9%, tunnel-16 +41.1%, tunnel-24 −48.2%,
simple-6 −31.1%. **Any per-scenario delta on these maps below ~±15% is noise**;
only the 1500-agent rand maps and 200-agent room maps give a usable
single-run signal. This is why the maze-B "+17.9%" headline should be treated as
suggestive, not load-bearing — its pct0/pct20 distributions overlap (§2b).

---

## 4. Does lookahead change congestion, or just reshuffle? (mechanism)

Median-rep secondary metrics, pct0 → pct20 (`lookahead_confirm_medians.csv`):

| map | fin Δ | cong0 | cong20 | Δcong | svc0 | svc20 | svc Δ | tpa0 | tpa20 |
|---|--:|--:|--:|--:|--:|--:|--:|--:|--:|
| rand-C | +13.1% | 0.917 | 0.919 | +0.002 | 1191 | 1112 | **−6.7%** | 7.30 | 8.26 |
| rand-A | +5.1% | 0.908 | 0.909 | +0.001 | 1735 | 1618 | **−6.7%** | 5.32 | 5.59 |
| tunnel-16 | +28.4% | 0.968 | 0.958 | −0.010 | 625 | 518 | **−17.2%** | 21.81 | 28.00 |
| tunnel-20 | +11.6% | 0.968 | 0.967 | −0.002 | 754 | 677 | −10.2% | 18.50 | 20.65 |
| maze-B | +17.9% | 0.984 | 0.972 | −0.012 | 785 | 788 | +0.4% | 12.16 | 14.34 |
| room-A | −1.7% | 0.517 | 0.523 | +0.006 | 1022 | 1051 | +2.8% | 7.33 | 7.21 |

**Verdict: lookahead does NOT move congestion. It reshuffles *who picks up which
task when*, cutting service latency.** Per-scenario Pearson correlations of the
pct20 gain%:

```
corr(Δ avg_service_ticks, gain%) = -0.612   <- the mechanism (Pearson, n=28)
Spearman(Δ avg_service_ticks, gain%) = -0.759   <- rank-corr even stronger, not an outlier artifact
corr(Δ congestion_share,  gain%) = -0.365
corr(baseline service_ticks, gain%) = -0.211   (weak)
corr(baseline idle_share,    gain%) = -0.198   (weak)
corr(baseline congestion,    gain%) = +0.190   (weak)
corr(agents_num,             gain%) = +0.062   (~none)
```

The Spearman rank correlation (−0.759, monotone across all 28 non-degenerate
maps) is stronger than Pearson, confirming "lookahead helps ⇔ service latency
drops" is the robust mechanism, not driven by one outlier map.

- Mean |Δ congestion_share| = **0.0038** (max 0.0156) vs baseline range
  0.435–0.985. Congestion is structurally fixed by the map+planner; the
  scheduler cannot touch it. This matches the LRR-winner finding that *myopia
  and congestion mutually reinforce* — congestion lives in path execution, not
  task choice (Jiang et al., WPPL).
- The win is **earlier availability**: by reserving the next task for a
  soon-to-free busy robot (positioned at its completion endpoint,
  `topk_hungarian_greedy_scheduler.cpp:113-184`), the robot starts the next
  task immediately on freeing instead of waiting a scheduler tick + a fresh
  long assignment. That shows up as lower `avg_service_ticks` and higher
  `tasks_per_agent`, **not** as lower congestion. This is precisely the
  "idle-time / earlier-availability" lever from Liu et al. (1912.00253).
- Mechanism is code-verified: the claimer's framework assignment is reverted
  (`solve()`, lines 727-732: `desires[r] = robots[r].task_id`), so the only
  effect is steering free robots off the claimed task in the current tick.

---

## 5. Why rand gains and room loses (the asymmetry, with numbers)

It is **not** "open vs narrow" — it is **congestion-bound vs not**, and
**free-robot supply**.

`lookahead_highpct_freetasks.csv`, single run, trajectory to extreme pct:

| map | metric | pct0 | pct30 | pct50 | pct100 |
|---|---|--:|--:|--:|--:|
| rand-C | finished | 11683 | 12439 | 12481 | **13676** |
| rand-C | svc_ticks | 1159 | 1174 | 1211 | 1235 (+6.6%) |
| rand-C | tasks/agent | 7.79 | 8.29 | 8.32 | 9.12 |
| rand-A | finished | 8066 | 8025 | 8043 | **8777** |
| room-A | finished | 1424 | 1477 | 1411 | **1125 (−21%)** |
| room-A | svc_ticks | 1011 | 1172 | 1312 | **1598 (+58%)** |
| room-A | tasks/agent | 7.12 | 7.38 | 7.05 | **5.62** |
| room-B | finished | 715 | 708 | 685 | **546 (−24%)** |
| room-B | svc_ticks | 2407 | 2326 | 2453 | 2668 |

**rand (1500 agents, ~50 free):** plenty of free robots; claiming a task for a
soon-free busy robot doesn't starve anyone — a free robot just takes the next
task. svc barely rises even at pct=100. Throughput keeps climbing because
robots chain tasks with no gap. Open topology means a reserved task that waits a
few ticks for its claimer costs little.

**room (200 agents):** in the low-congestion regime, the loss is *blocking /
detour*, not flow. Over-claiming reserves tasks that then sit **idle waiting for
a claimer that is still far from free** — free robots are steered off them and
go fetch worse tasks. The reserved task's clock keeps ticking → svc explodes
(+58% at pct=100) and `tasks_per_agent` collapses (7.12→5.62). The system has
*too few* free robots to absorb the claims. This is the classic
over-anticipation failure: reserving for the future starves the present.

This is why **maze-A/B+room-A/B+rand-A/B/C/D aggregate is monotone-ish up to pct100** (rand dominates the
sum) while **room is monotone-down**. The chosen pct=20 is the point where rand
is already winning big and room's loss (−1.7%) is still small.

Caveat: the high-pct CSV is single-run and noisy — total shows +5.6% at pct100
but −1.5% at pct80 (`lookahead_highpct_freetasks.csv`); the non-monotone
pct80 dip is run noise, not signal. Trust the *direction* (rand up, room down),
not the exact per-pct totals.

---

## 6. fulfill-A pct=20 ⇒ K=1000 "regression" — quantified

fulfill-A has 10000 agents, ~5000 free tasks, budget 5000 ms, so pct=20 ⇒
K≈1000. Absolute-K single-run sweeps:

`lookahead_sweep_K_0_50_200_500.csv`:

| K | finished | Δ vs K0 | svc_ticks | cong |
|--:|--:|--:|--:|--:|
| 0 | 9702 | — | 4394 | 0.931 |
| 50 | 9842 | +1.44% | 4420 | 0.930 |
| 200 | 9732 | +0.31% | 4390 | 0.931 |
| 500 | 9903 | +2.07% | 4458 | 0.930 |

`lookahead_bigK_0_1000_2000_4000.csv`:

| K | finished | Δ vs K0 | svc_ticks | cong |
|--:|--:|--:|--:|--:|
| 0 | 9737 | — | 4426 | 0.931 |
| 1000 | 9599 | **−1.42%** | 4551 | 0.931 |
| 2000 | 9711 | −0.27% | 4490 | 0.930 |
| 4000 | 9763 | +0.27% | 4453 | 0.931 |

**The K=1000 −1.42% is a single run inside the noise band.** Evidence it is not
robust:
- The two independent **K=0 baselines disagree by 0.36%** (9702 vs 9737) with
  zero config change — that is the noise floor.
- K=1000 (−1.4%), K=2000 (−0.3%), K=4000 (+0.3%) is **non-monotone** — if large
  K genuinely hurt, it would worsen with K. It doesn't.
- `avg_service_ticks` 4426→4551 (+2.8%) is within the K-sweep scatter
  (4390–4551), and `congestion_share` is flat 0.930–0.931 throughout — same
  "lookahead doesn't touch the bottleneck" story.

So the FINAL.md claim "fulfill pct20→K1000 was −1.4%" is **directionally weak,
not a confirmed regression**. fulfill-A is congestion-bound at 0.931 and the
scheduler choice barely matters there at all: in
`baseline_9sched_fulfillA.csv`, all 9 schedulers land in 9392–9835 (a 4.7%
spread), with TOPK_HUNGARIAN_GREEDY (9835) only +0.4% over stock DEFAULT
(9792). **On fulfill-A the scheduler is essentially a wash; the budget and the
planner/executor own the result.** A single global pct is fine for fulfill
precisely because nothing the scheduler does there moves throughput much.

---

## 7. Rejected variants — confirmed by data

- **queue_depth ≥ 2 (pre-claim chains)** — net negative (`queue_depth_x_pct.csv`):
  at pct10, qd2 −2.81% / qd3 −7.05%; at pct20, qd2 −2.26% / qd3 −8.20%. Damage
  concentrated in tunnel (qd3 −10.0% at pct10) and maze-A/B+room-A/B+rand-A/B/C/D (−6.9%). Chains
  over-reserve spatially-linked tasks; with no free-robot slack the reserved
  tail rots. Code: `preclaim_queue_chains()`
  (`topk_hungarian_greedy_scheduler.cpp:187-219`) marks `task_to_robot` so free
  robots skip them entirely — same over-anticipation failure as room@high-pct,
  amplified.
- **offset_weight > 1** — neutral-to-negative at pct20 (`offset_weight_sweep.csv`,
  baseline ow1=44456): ow2 −3.82%, ow4 −2.04%, ow8 −3.12%. It trades rand for
  room/maze (ow1 rand-C=13612 room-A=1436 maze-B=728 → ow4 rand-C=13461
  room-A=1490 maze-B=770) but the rand loss outweighs. Net: don't penalize the
  completion-wait.
- **High pct (30–100)** — aggregate does not beat pct20 reliably and room
  collapses (room-A −21%, room-B −24% at pct100; §5). The single-run pct100
  "+5.6%" is noise (pct80 = −1.5%).

---

## 8. Scheduler cost of lookahead (budget side-effect)

Median-rep `avg scheduler time (ms)`, pct0 → pct20:

| map | agents | sched_ms0 | sched_ms20 | Δ |
|---|--:|--:|--:|--:|
| rand-A | 1500 | 3.255 | 17.505 | **+438%** |
| rand-C | 1500 | 4.639 | 17.308 | +273% |
| room-A | 200 | 0.425 | 0.681 | +60% |
| maze-B | 50 | 0.178 | 0.277 | +55% |
| tunnel-16 | 16 | 0.171 | 0.242 | +41% |

On the 1500-agent rand maps the matching matrix grows with K, pushing scheduler
time 3–5× (3.3→17.5 ms). At the current budget this is harmless (throughput
still rises), but it is a **latent risk** if the per-tick budget tightens or the
scheduler runs every tick — at K≈300 (pct20 on 1500 free tasks) the matrix is
N≈300+claims, near the Hungarian `threshold=2000` but with O(N·M') build cost.
Worth watching if pct is ever raised or budgets cut.

---

## 9. The true bottleneck and where the scheduler can/can't help

- **The bottleneck is congestion in path execution**, not task assignment.
  `congestion_share_of_wait` ≈ 0.90–0.985 on all real maps and is **invariant**
  to assignment policy (Δ ≤ 0.016). No scheduler change in this whole sweep
  moved it. This is consistent with the LRR literature: congestion arises from
  free-flow shortest-path execution and myopic windowing, and it mutually
  reinforces with planning myopia (Jiang et al. WPPL; congestion-avoidance /
  guidance-graph line, arXiv 2404.16162, 2411.16506). **Throughput on maze-A/B+room-A/B+rand-A/B/C/D/
  tunnel/maze is owned by the planner + executor + guidance, not the scheduler.**
- **Where the scheduler *can* help**: shaving **service latency** — the gap
  between task release and pickup, and the gap between finishing one task and
  starting the next. Lookahead exploits exactly this by pre-committing the next
  task to a soon-free robot. The lever is real but small in aggregate (+2.8…
  +5.9%) and only pays where there is **free-robot slack to spend** (open rand
  maps, 1500 agents / ~50 free). This is the "earlier-availability / idle-time"
  lever (Liu et al. 1912.00253) applied to the *agent* side rather than stations.
- **Where the scheduler *cannot* help / hurts**: low-congestion structurally
  blocked maps (room) where the loss is detour/blocking, and tight-supply maps
  where claiming starves the present. There the right scheduler move is to do
  **less** anticipation, not more.
- **Net recommendation for submission** (metric = summed throughput): keep
  lookahead **on at pct≈15–20**, accepting it is essentially a rand-A/rand-C
  optimizer (+~11% on rand-C, supporting rand-A) with near-zero or slightly
  negative effect elsewhere. The honest expected aggregate uplift is **≈ +4–5%**,
  not a guaranteed +5.6%. If a single global pct must serve both fulfill and
  cross-map, pct≈15 is the safer compromise (fulfill is a scheduler-wash anyway).
  Do **not** raise pct toward 100 (room collapse) and do **not** enable
  queue_depth≥2 or offset_weight>1.

---

## Sources (literature lens)

- League of Robot Runners overview: <https://pathfinding.ai/projects/league-of-robot-runners/>
- Scaling Lifelong MAPF to Realistic Settings (10k agents, 97.7% density, congestion): <https://arxiv.org/abs/2404.16162>
- WPPL — 2023 LRR winning solution (myopia↔congestion mutual reinforcement): <https://github.com/DiligentPanda/MAPF-LRR2023>
- Idle Time Optimization for Target Assignment and Path Finding (earlier-availability lever): <https://arxiv.org/abs/1912.00253>
- RMCA — regret/marginal-cost coupled task assignment, anticipatory over not-yet-picked-up tasks: <https://ar5iv.labs.arxiv.org/html/2110.14891>
- Online Guidance Graph Optimization for Lifelong MAPF (congestion lives in routing): <https://arxiv.org/pdf/2411.16506>

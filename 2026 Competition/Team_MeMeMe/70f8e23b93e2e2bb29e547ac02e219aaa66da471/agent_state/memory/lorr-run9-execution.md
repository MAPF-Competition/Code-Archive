---
name: lorr-run9-execution
description: "RUN 9 OPEN (12 Jul) = LoRR 2026 EXECUTION track, after Scheduling hit its ceiling (RUN 8 → lifelong-c92, pivot). User charter: old playbook — build a credible+diverse local delay benchmark FIRST, then a research pass to enrich the knowledge base, then loop-optimize incrementally. Ethos: lightweight / fast / high-concurrency, and MUST fuse rotate + tick + traffic-flow into the executor. We submit ONLY the executor (default_executor.cpp: process_new_plan staging + next_command per-tick GO/STOP; temporal reschedule ONLY, no reroute). Reference planner + reference scheduler fixed. Executor value only shows under DELAYS (2026-new). SES v1 (LORR_SES=on, in-tree) = Switchable-Edge-Search delay bypass (follower overtakes delayed queue-front, acyclicity-checked); smoke 12 Jul = 0 errors at native pDelay 0.57% (viable today) but +0 throughput (delay too low to matter). Correctness is PARAMOUNT (any collision/deadlock = simulator error = invalid). Track = Execution ($2500/$500) + counts in Combined. Plan: Execution first, THEN Combined."
metadata: 
  node_type: memory
  type: project
  originSessionId: 47d8e9f0-654b-42d5-a82f-555261e2a749
---

**RUN 9 CHARTER (user, 12 Jul, verbatim):** "按照我们的老套路来吧。就是我们先搞一个比较可信
且diverse的local benchmark 然后做我们可以做一遍 research去先充实一下知识库 看一看有什么
solid idea 我们可以apply 然后用loop 的方式 一点点提升。我们的主旨还是 轻量 快捷 高并发 然后
要 融合 rotate，tick 和 traffic flow！"

Same 3-phase playbook as the Scheduling run [[lorr-progress]]: (1) build a competition-faithful,
diverse, signal-bearing LOCAL benchmark; (2) a RESEARCH pass to enrich the knowledge base and
surface solid, implementable ideas; (3) loop-optimize (Fable RESEARCH → Opus IMPLEMENT → Opus
TEST 2-draw + non-regression gates → Fable JUDGEMENT → ledger). Model policy + methodology
inherited from RUN 8. Cost NOT a concern [[lorr-cost-no-concern]].

**THE TARGET = the executor.** We submit ONLY `Start-Kit/default_planner/default_executor.cpp`
(execute_process_new_plan = stage planner actions into windowed executable actions; execute_next_command
= per-tick GO/STOP per agent). Organizer supplies FIXED reference planner (kit Traffic-Flow Guided
PIBT) + FIXED reference scheduler. Executor does **temporal rescheduling ONLY — NO rerouting**, and
must stay collision/deadlock-free (any violation = simulator ERROR = invalid solution, worse than low
throughput). The executor only earns value under **stochastic delays** (2026-new: per-tick
Bernoulli/Poisson, magnitude 1-200 ticks) + geometric (bubble) collisions.

**BENCHMARK RECIPE (Execution track, analogous to Scheduling's T0/T1):** binary = any lifelong-cXX
(all compile default_executor.cpp). T0 = `LORR_LACAM_MAX_CELLS=1 LORR_SCHED_MAX_CELLS=1` (ref planner
+ STOCK scheduler + STOCK executor). T1 = same + `LORR_SES=on` (our executor) — or whatever new
executor flag we add. Δ = T1−T0 = pure executor value. KEY: native mock26 delay is LOW (pDelay~0.57%),
so executor value is invisible → must build a **delay-stress suite** (crank pDelay toward the 0.02 spec
ceiling + raise delay magnitude) that ALSO stress-tests correctness (more delay events = more same-tick
delay-expiry races = the SES killer). gen26.py delayConfig knobs: pDelay∈[0.0005,0.02], eventModel
bernoulli|poisson, minDelay/maxDelay∈[1,200], durationModel uniform|gaussian. Cleanest build = clone
diverse mock26 instances, edit ONLY delayConfig (isolate the delay axis, same congestion structure).

**SES v1 status (12 Jul smoke):** LORR_SES=on ran 0 errors on 4 delay-bearing instances (CITY-21/
WAREHOUSE-19/RANDOM-06/ROOM-26, 1000 steps) = viable on today's code; throughput Δ=+0 (CITY-21 −2,
ROOM-26 +2) because pDelay 0.57% is too low to matter. 0-err at LOW delay does NOT guarantee 0-err at
HIGH delay — the delay-stress suite re-tests the race. Mechanism: follower overtakes a delayed
queue-front by flipping passing order at shared cells, acyclicity-verified via waits-for chain; race =
inDelay read at decision time can expire same-tick (has a "v2 race guard", history says still fragile).

**THREE REALITIES TO FUSE (user directive) — every lever must account for these:** (1) **rotate** —
orientation + CR/CCR turn actions cost ticks; moves are not unit-cost; head-to-head/turn interactions
are geometric. (2) **tick** — actions take 3-10 ticks, delays are per-tick; executor works at TICK
granularity (finer than action/plan granularity) — where delay-recovery lives. (3) **traffic flow** —
congestion field (our LTM + kit flow_view()); an execution policy can use congestion to decide who
yields. Classical TPG/MCP/BTPG assume unit-cost, orientation-free, resume-after-delay — the LoRR
rotate+tick+bubble+stochastic-delay model is richer = the headroom.

**STATUS 12 Jul — CYCLE 1 DONE: E1 TAILGATE PROMOTED. Execution LINE 1 = lifelong-x1.** Research
wrote bench/COMPARE_executor.md (ref-executor teardown, SES autopsy, TPG/MCP/SES/BTPG lit, E1-E5 ranked
queue). E1 = counter-aware pipelined following: follower B FW-blocked behind occupant A (mid-FW OUT same
dir) gets GO iff (B.count+1)<=A.count — B's box next tick never passes A's box now. Fuses tick (counter
arithmetic) + geometry (eps-touch legal) + rotate (rotating A degenerates to stock MCP). Race-immune by
construction (re-derives invariant from observed state each tick, never reads inDelay). env LORR_TG now
default-ON (=off/0 reverts). 2-draw (agentCounter=10, steps 1000): RANDOM-06 open-flow ROCK-SOLID
+18/+17 (pDelay0) & +17/+15 (high-delay) = 4 paired confirms ~4σ; 0 errors in all 24 arm-runs; 0 harm
anywhere (WAREHOUSE-19 56001 fires → within noise). HYPOTHESIS REFRAMED: corridors NOT headway-bound
(Little's law — chokepoint servers meter output); E1 is a **sustained-flow** lever (open maps), not a
corridor lever. Expected payoff: random-small, orz900d, Fulfilment long lanes; neutral maze/room/Iron.
NOISE FLOOR established ~±4/inst, ±14-17/suite (planner jitter, present even at pDelay=0). SES/E2 datapoint:
helps intersections (CITY-21 +36 @ high delay) but hurts corridors (WH −4/MAZE −9) → E1(flow)+E2(intersections)
COMPLEMENTARY. **NEXT (Cycle 2, Fable-recommended, parallel):** (1) rebuild benchmark — 12-14 maps incl
proper open-flow + orz900d/Fulfilment analogs + IRON-07 regression; counter sweep 3/5/10; 2-3k steps;
≥3 draws (2 was too few — WH-19 flipped −3/+15); mechanism columns (TGfires + convoy headway). (2) E2-salvage
impl (two-phase tick: positional-undo rollback D2, reachability guard on ALL flipped cells, real bounded
cycle-DFS D1/D3; STOP honored unconditionally = race-proof). Binaries: lifelong-e1 (test), lifelong-x1
(promoted line, TG default-on). Scheduling line FROZEN = lifelong-c92 @ ~16090. Bench variants added to
mock26/ (suffix -hd/-c10off/-c10hd; suite.json backed up as suite.json.bak_pexec; NEVER re-run gen26).

**CYCLE 2 (12 Jul, in progress):** E1 GAME/orz900d confirmation done — E1 HOLDS (suite Δ +36/+33 both
draws, IRON-07 error regression PASSES 0-err) but regime is NARROWER than "open maps": GAME-02 fired
198001× → Δ +0/+0 (orz900d gridlocks at forced counter=10/full-team 3653, only 27-107 tasks finish).
**RANDOM-06 remains the ONLY converter (now 6/6 draws positive: +18/+17/+17/+15/+24/+37).** REFINED
REGIME: E1 converts on HIGH-FLOW / LOW-CONGESTION instances (RANDOM-06 finishes 1175 tasks = flow-limited
→ headway converts), NOT gridlocked ones. Forcing counter=10 + full team GRIDLOCKS big maps → benchmark
must sweep DENSITY (team size) to expose each map's high-flow regime, not just crank counter. E1 promotion
UNCHANGED (real high-flow gain, 0 harm, 0 err, greenfield). NEXT = implement E2 SES-2P (two-phase overtake,
COMPARE_executor.md §7-E2/§3): phase A commit flips (positional-undo D2, reachability guard on ALL flipped
cells D1-downstream, bounded cycle-DFS D3), phase B derive GO/STOP from FINAL tpg (D1 structural). Kills
S2 (frozen agent serializes crossing traffic at intersections) — E2's proven regime = native-team high-delay
CITY (CITY-21-hd showed SES +36 in de-risk). Race-proof: STOP honored even if delay expires same-tick.
Test E2 on native-density high-delay intersection variants (-hd), NOT counter=10 (gridlocks). Loop runs
autonomously per [[lorr-no-approval-needed]].

**CYCLE 2 E2 RESULT + BENCHMARK CRISIS (13 Jul):** E2 SES-2P implemented (fork, binary lifelong-e2,
env LORR_E2 default off). **CORRECTNESS SALVAGED — the achievement:** two-phase structure → IRON-07
(SES v1/v2 killer) 0 errors both draws, 0 NEW errors anywhere. The race that killed SES (107→22 errors)
is closed. BUT **VALUE UNPROVEN:** draw1 suite +66 → draw2 +0, per-inst signs flip. Root cause = the hd
benchmark (native-team, pDelay 1.8%) has ENORMOUS run-to-run noise: E2=off vs E2=off drifted 305→351 =
**±46 suite** (WAREHOUSE-19-hd 12→25 doubled). +66 was inside noise. E2 verdict = KEEP-OFF (correct, value
unproven), NOT rejected. **BENCHMARK IS THE BLOCKER (recurring all cycle):** extreme configs are unusable —
counter=10 GRIDLOCKS big maps (E1 GAME-02 198k fires → +0, only 27-107 tasks finish); pDelay 1.8% EXPLODES
variance (±46). The ONLY clean signal all cycle = RANDOM-06 native-ish (756-1216 tasks, ±4 noise). LAW:
signal quality ∝ ABSOLUTE throughput (high flow → small relative noise); throughput ∝ inverse density.
**CYCLE 3 = REBUILD BENCHMARK (blocking):** moderate density / high flow (hundreds+ tasks so relative
noise small), moderate delay ~0.8-1% (E2 engages without variance blow-up), 3000 steps, ≥3 draws, diverse
families incl IRON-07 error-regression. Method: SCREEN native mock26 instances (competition-faithful) for
flow-limited + low-noise ones (like psched screen did for scheduling), or density-sweep to each map's
flow sweet-spot. THEN re-measure E1 (confirm open-flow gain) + E2 (intersection value) on the clean suite.
Binaries: lifelong-x1 (E1 line, TG on), lifelong-e2 (E1+E2, E2 off). E1 stays promoted (RANDOM 6/6 draws).

**CYCLE 3 — NOISE ROOT CAUSE RESOLVED (13 Jul, critical methodology):** the benchmark "noise" is ALGORITHMIC,
not CPU-load. Isolated back-to-back identical runs (constant 129.8s wall) still vary: CITY-03-md pDelay=1%
= 205/224/249 (±10%); SAME instance at pDelay=0 = 282/283/293 (±2%). So the DELAY REGIME amplifies noise.
Delays THEMSELVES are deterministic (DelayGenerator src/DelayGenerator.cpp:12 `rng(config.seed)` — seeded
from the instance's fixed delayConfig.seed). Root cause = the reference planner's residual RNG (pibt.cpp:76/81
`rand()` tie-break; srand(0) set once at planner.cpp:543) gets AMPLIFIED by delay-induced replanning/branching
— likely the lacam.cpp builder std::thread (starts even at LORR_LACAM_MAX_CELLS=1) making thread-scheduling
nondeterministic. NOT easily fixable without touching reference code (unfaithful). Earlier catastrophic craters
(E2c draw2 CITY-03 =40, hd off-vs-off ±46) = this ±10% PLUS CPU contention from concurrent processes/ticks
during a batch. **MEASUREMENT STRATEGY (locked):** (1) delay-INDEPENDENT levers (E1 headway, E4 flow-staging)
→ measure on **pDelay=0** low-noise instances (RANDOM-06-c10off ±0.5%, CITY-03-c0 ±2%) = CLEAN + fast; (2)
delay-DEPENDENT levers (E2/E3) → LOCAL measurement is ±10%-limited (needs many paired draws + median, or defer
to eval-box submission where 32 vCPU is consistent + delay seeds fixed); (3) run experiments ISOLATED (no
concurrent sims/heavy tick work) to avoid contention craters. **GO-FORWARD:** E2 stays correct-but-parked
(value measurement-limited). Next lever = **E4 FLOWSTAGE** (flow_view/LTM-informed yield ORDER at staging;
delay-INDEPENDENT → clean pDelay=0 measurement; fuses TRAFFIC-FLOW = the 3rd user-required fusion, unused so
far). Fast-core for delay-independent levers = RANDOM-06-c10off + CITY-03-c0 + CITY-21/26 pDelay0 variants,
jobs=2, isolated. Instance CITY-03-c0 (pDelay=0) added. Per [[lorr-fast-iterate]] + [[lorr-no-approval-needed]].

**CYCLE 3 CONT — CLEAN-CORE ATTEMPT FAILED, MEASUREMENT WALL confirmed (13 Jul):** the pDelay=0 "clean
core" is NOT clean on CITY. off-vs-off (same config, pDelay=0, jobs=1): RANDOM-06-c10off ±6 (±0.5%, the
ONLY stable instance) but CITY-03-c0 +20, CITY-21-c0 129→172 (+43), CITY-26-c0 233→295 (+62), SUITE +119.
Worse: SAME instance CITY-03-c0 = 282/283/293 in a DEDICATED isolated probe (det3) but 213/233 in the
run.py batch = a 25% swing from environment (run.py passes the instance commMs 3097 as planTimeLimit vs
det3's default budget; PLUS batch/tick CPU contention). E1 on the clean core came out noise-dominated
(Δ +36/−47 suite; even RANDOM-06-c10off −23/+2 at 1500 steps vs its clean +18 at 1000 steps → E1's benefit
is step-count / regime sensitive too). **VERDICT: local measurement of SMALL executor effects (~few %) is
UNRELIABLE on this 16GB box** — noise sources stack (planner rand()/thread nondeterminism ±2%, delay
amplification ±10%, CPU contention craters, planner-budget sensitivity, run.py-vs-direct 25%). Unlike the
SCHEDULER (+210%, survived ±210 noise), executor levers are small and get swamped. Only RANDOM-06-c10off
@1000 steps is a trustworthy signal (where E1 showed clean +18 ×6). **STRATEGIC JUNCTURE surfaced to user
(not routine work): how to handle the measurement wall — (A) true-isolation harness (direct binary, 1 sim,
zero concurrency, few stable maps, many draws), (B) chase only BIG-effect levers (accept small ones
unmeasurable), (C) eval-box submission measurement (5/day cap), (D) bank E1 as the executor win and move on
(Combined track / wrap Execution).** E1 PROMOTED stands (lifelong-x1). E2 correct-parked. Loop PAUSED at
this fork pending user direction.

**USER CHOSE B (13 Jul, "先b吧" = chase BIG-effect levers first).** B-triage done: E2 at MAX delay
(pDelay 1.5%, delay[60,150], CITY, 5-draw median) = off 156 / on 164 = +8 (+5.1%) vs off-noise sd 15
(NOT significant) and **max flips = 1** (E2 barely engages even at max delay — CITY road structure rarely
makes a follower queue directly behind a delayed front; that pattern is a corridor thing, and corridors
gridlock). **VERDICT: delay-bypass family (E2/E3) = LOW CEILING → do NOT build E3** (saved the big build).
Under B, the delay family is out. **Best remaining lever = E4 FLOWSTAGE** (flow_view/LTM-informed yield
ORDER at staging; delay-INDEPENDENT = clean-measurable; fuses TRAFFIC-FLOW = user's unused 3rd fusion;
research EV +2-8% on intersection-dense CITY; stacks with E1 = different slack). Not >10%-big but real +
MEASURABLE (unlike the delay family). MEASUREMENT: use TRUE-ISOLATION (direct binary, 1 sim, nothing
concurrent) — det3 proved isolated CITY is clean (282/283/293) while run.py batch is noisy (contention/
budget). NEXT = implement E4 + isolation harness. If E4 also comes up small → executor genuinely tapped
(E1 the only win) → recommend Combined track. Per [[lorr-fast-iterate]] stall rule + [[lorr-no-approval-needed]].

Related: [[lorr-progress]] (RUN 8 Scheduling, ceiling+pivot), [[lorr-startkit-interface]] (executor API),
[[lorr-competition-overview]] (Execution track $2500/$500), [[lorr-pivot-rule]], [[lorr-cost-no-concern]].

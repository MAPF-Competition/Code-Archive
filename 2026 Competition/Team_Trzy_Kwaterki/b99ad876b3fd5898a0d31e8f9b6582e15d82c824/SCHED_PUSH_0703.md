# sched-push — 2026-07-03: Scheduler-track catch-up (beat SmartPath 6.322)

Ask: understand where scheduler ALONE is far behind, close it. Board: SmartPath
sched #1 @6.322 (sub 7-02), us (Trzy Kwaterki = sched-ironfix bbc42b14) #2 @5.519.
Wins here likely transfer to Combined (same my_scheduler).

## Gap decomposition (points, today's global-best denominators)
orz .295 | maze-A .197 | room-A .109 | fulfill-B .085 | fulfill-A .082 |
fulfill-C .081 | maze-B .077 | bos .034 | iron .029 (vs hcp-best 27173: .074) |
room-B .018 | rand-A −.182 (WE lead field: 9896 vs their 6846).
Σ = 0.80. Denominators: maze-A 198, room-A 952, orz 12022, iron 91353,
fulfill-B 72729 → 1 maze-A task = 0.005 pts; orz +1k = 0.083.

Key field facts:
- SmartPath sched-orz ≥8.5k since May 20 (5 subs, band 7.8-9.9k) — robust simple
  mechanism, not draw luck. Their sched-orz 9915 ≈ 86% of global best 11579.
- SmartPath maze-A sched 162 > our COMBINED 159 (!!) — scheduler assignment
  quality, ref planner suffices at 50 agents.
- hcp iron sched 27173 (May 4!), Someone 26368 (Apr 28) vs ours 21476.
- Blank404 (near-stock): orz 459, iron 11581 — stock scheduler is BAD; the top
  sched boards are real machinery, not us-below-default.

## Structural reads (sched-ironfix code)
- `pick_best_task` stops at FIRST non-empty bucket radius → nearest-task
  locality only; never sees farther-but-shorter tasks (no SJF).
- Reassignment legal until task OPENED (TaskManager rejects only
  idx_next_loc>0). >400 greedy has LORR_REMATCH (oracle-gated → orz only);
  Hungarian small maps NEVER rematch.
- tau deadhead gate: needs apsp_ready (orz-band only) AND reveal<1.15 → inert
  on orz (reveal 1.5). LORR_TAU_FORCE added to bypass reveal check.
- Hungarian cost = get_h CELLS only — turn-blind while 1 rot = 1 fwd.
- sched-track baked: maze/rand cap 0.75N; room zone+xcap33+cap 0.60N;
  orz cap 0.30N + closure(src4,close6); iron pocket3, no cap, no oracle.

## THE tick-budget smoking gun (farm, ref planner, sched track)
- maze-A baseline 142: idle_unassigned 25.7%, pool CONSTANT 75, 13/50 agents
  (26%) finish ZERO tasks → active_cap 37 parks 13 agents against a full pool.
- room-A baseline 429: idle_unassigned 44.1%, pool CONSTANT 300, 77/200 agents
  (38.5%) ZERO tasks (cap 120 + X-park 33). forced_delay 19.7%.
Parked capacity = the dominant sched-track waste on small maps. Caps were
validated in COMBINED (strong planner, congestion real); ref-planner sched
track at 50-200 agents has blocked_wait only ~15% → uncap probes queued.

## Farm A/B results (mevspace, rrb_6a6228a54b8e / rrb_0dd41195be13, --track sched)
Levers built today (all env-gated default-off, commit a1b6f4a + 2f28ec6 + TURNH):
- LORR_SMALL_REMATCH(+_EPS): commit-late Hungarian, release unopened each round
- LORR_SCHED_RSCAN(+_MAX): scan k rings past first non-empty, rank total makespan
- LORR_TAU_FORCE: deadhead gate on natural-buffer maps (orz)
- LORR_SMALL_TURNH: exact turn-aware Hungarian ((cell,ori) BFS/agent + chain DP)

| run | config | tasks |
|---|---|---|
| maze-A | base (OMP4) | **142** (eval 124) |
| maze-A | REMATCH eps4 | 123 (−13%) |
| maze-A | REMATCH eps8 | 131 (−8%) |
| maze-B | base | 134 (eval 171 — farm sits below eval here) |
| maze-B | REMATCH eps4 | 142 (+6%) |
| room-A | base | 414 (eval 410) |
| room-A | REMATCH eps4 | 429 (+3.6%) |

**REMATCH: MIXED — maze-A −13/−8%, maze-B +6%, room-A +3.6%. maze-A EPS trend
says churn hurts there (longest tasks → most walked progress lost per swap);
shorter-task maps mildly benefit. Not a clean bake candidate yet.**

| maze-A | cap50 (=off) | 139 (≈base) — idle 25.7%→0.5% but blocked 15.5%→33.3% |
| maze-A | DISP=2 | 131 (−8%) |

**CAP-OFF: congestion conserved.** Freed capacity converts 1:1 into blocked_wait
(maze-A saturates ~37-50 agents under ref planner). The 26% zero-task agents were
a red herring — parked bodies were the cheapest place to store excess fleet.

## ★ WIN: room commit-late rematch (replicated pairs, clean separation)
| room-B | base | {768, 914} mean 841 (noise ±9%!) |
| room-B | REMATCH eps4 | **{1001, 1034}** mean 1017 = **+21%**; min(rematch) > max(base) |
| room-B | REMATCH eps8 | 968 |
| room-A | base | {414, 395} mean 405 |
| room-A | REMATCH eps8 | **{441, 427}** mean 434 = **+7.3%**, separated |
| room-A | REMATCH eps4 | 429 |
| room-B | TURNH | 957 — inside base noise band after 914 anchor: UNPROVEN |
Projected eval (farm ratio 0.77-0.85): room-B ~785-865 vs SmartPath 666, room-A
~425 vs their 508 → rematch ≈ +0.15-0.2 pts total. Mechanism: long run + short
tasks → early far-lock corrections compound; maze-A (longest tasks) inverts.

## Noise discipline (learned mid-day)
maze-B TURNH first draw +18% (158) REFUTED by replicates (119, 130 vs base
134/151). maze same-config spread ±15%; room-B base spread ±9%. NOTHING on maze
is provable at n=1-3; stopped burning farm there. Caps flat everywhere
(room-A 414/410/414 at cap 120/160/200; maze cap-off 139≈base, cap30 −23%).

More probes: maze-A cap30 109 / DISP1 134 / TURNH 125 (vs OMP4-base 142 — OMP1
base pending, anchor suspect). maze-B TURNH **158 vs 134 (+18%)**; room-A TURNH
404 (−2.4%). TURNH+REMATCH maze-B combo queued.
Pending: EPS16 point, TURNH ×4 maps, cap-off/relax maze+room, zone-off room,
DISP 1/2 maze, orz cap1000/1100/REMATCH, fulfill-B RSCAN2/cap4000, fulfill-C
base/cap6000.

## Iron sched (parked for eval, not farm)
Farm iron-sched regime invalid (concurrent gridlock ≠ eval). The LORR_SCHED_REACH=1
dead-task skip was turned OFF from farm evidence in that invalid regime — at eval
~9.4% of fleet is silently lost to sealed-west tasks; REACH=1 eval A/B is the
cheap iron lever (+field proof: 3 teams ≥25k by mid-May). Next submission window.

## Submitted (user-approved)
- 13:33Z `sched-push:Scheduler` sha 8398fd8 = sched-ironfix + room-rematch bake.
  Awaiting resource.

## Big-map anchors (farm, --track sched)
- orz base (cap1200 defaults): **8434** (eval 6497 → farm overscore ×1.30;
  SmartPath eval 9915 ≈ farm 12.9k target)
- fulfill-B base: **26188** (eval 23905, ×1.10); **RSCAN=2: 28310 (+8.1%)** n=1,
  replicates queued
- Combined-track port branch `combined-schedport` (dev + REMATCH/RSCAN/TAU_FORCE
  knobs, default-off, rrb_cd1a10ca4089): paired room-B ±REMATCH ×2 +
  fulfill-B ±RSCAN queued — tests whether sched wins transfer under OUR planner.

## ★ WIN 2: orz collapse stabilizer (evening)
orz sched = COLLAPSE LOTTERY: base-family {7590,8434,8550,7952(tau)} all cascade
by bin 2-3 (blocked ~13%); plain REMATCH {7340,9585,14431,14445} bimodal — the
clean draws never gridlock (blocked 2.5%, gentle decay). Deadhead is NOT the
mechanism (p50 27-36 everywhere); SERVICE time is (good 3036 vs bad 3871).
**REMATCH + cap 0.25N=1000: {12809, 12816} — zero collapses, tight.** Baked
(e41c478): set_rematch(1) + cap 0.25N in the orz sched bootstrap. Expected eval
≈ 12.8k/1.30 ≈ 9.9k ≈ SmartPath 9915. REMATCH+close4/stuckS1 9626 (not it);
TAU_FORCE 7952 neutral.

## ★ WIN 3: fulfill-B activation cap (evening)
base {26188,26775} (tight ±1%) | RSCAN2 {28310,29585} +9% | RSCAN4 28433 flat |
**cap4000 {31127,30740} +17%** | cap3500 31111 (plateau) | cap4000+RSCAN2 27488
(NEGATIVE interaction — cap rides alone). Mechanism verified: blocked 46.7→23.4%,
service p90 4599→2842, p50 unchanged. Baked cap 0.8N gated rows==140&&cols==500
&& 4000<=agents<=6000. fulfill-C farm REGIME BROKEN (base 1615 vs eval 6953 —
×0.23) → C/A untouched pending eval A/B. bos RSCAN 7249 vs 7408 → RSCAN nowhere.

## v2 sub prep
rrb_876a8f8ad05c = sched-push e41c478 (room rematch + orz REMATCH/cap1000 +
fulfill-B cap4000). Validation runs queued (default env: orz / fulfill-B /
room-B must reproduce 12.8k / 31k / ~1000 bands).

## v2 VALIDATED (evening) — all three bakes reproduce on rrb_876a8f8ad05c
orz 12874 (stabilizer 3/3 clean: {12809,12816,12874}) | fulfill-B 30872 |
room-B 1002. TAU refuted (TAU_K6 8431 ≈ base). fulfill-A farm regime broken
too (base 529 vs eval 11754; cap8000 1078 = direction-only echo).
v2 = branch tip e41c478; the live queue.txt line auto-submits it after the
v1 (8398fd8) eval completes.

Projected v2 sched profile (farm/eval ratios): room-B ~790-860 (+0.13-0.2),
room-A ~430 (+0.02), orz ~9.9k (+0.28), fulfill-B ~28k (+0.06) ≈ **+0.5-0.55
pts → ~6.03-6.08 vs SmartPath 6.322**. Remainder = maze-A (.20, noise-bound),
fulfill-A/C (eval A/B only), iron REACH probe (.07+).

## ⚠ EVAL FALSIFICATION (v1 result, 7-04 00:xx)
sub 8398fd8 (room rematch only): **room-A 280 (band 380-508!), room-B 598** —
the farm win INVERTED at eval. Rest = normal draws (fulfill-B 25804 +8%,
rand-A 10350 best-ever, orz 6082, iron 21258, maze 115/156, bos 6820).
Board kept sched-ironfix (best-sub logic) — no standing lost.
Diagnosis (most plausible): rematch releases all unopened assignments →
Hungarian matrix ~200×400 + O(n³) EVERY round; eval cores/jitter blow the
scheduler slice; the timeout path degrades to greedy fallback. Farm's fast
cores masked it. LESSON: farm→eval transfer fails for COMPUTE-HEAVY scheduler
changes; time-guard any matrix growth before shipping.
ACTION: v2 (e41c478) intercepted before cron; v3 fe3890f pushed = orz
REMATCH+cap0.25N + fulfill-B cap0.8N only (greedy-path, O(1)-cheap, no room
change). Room rematch default OFF pending a time-guarded variant
(budget check → skip release when matrix build > slice/2).

## 7-04 morning — PROBE PAYS + true room culprit found
sched-probe (8265977) eval: **fulfill-B 27101 (+13%), fulfill-C 7460 (+7.3%),
orz 7445 (+14.6%)** — the cap/rematch bakes validate at eval. iron REACH
neutral (21563). BUT room-A 357 again (rematch OFF!) → the room killer was the
UN-GATED APPLY-TIME HARD CAP the rematch commit introduced (original = sawtooth
above cap via early-return; mine pinned at exactly cap). Fixed 3cd481f. The
-t500 stress suite REFUTED the budget-blowout diagnosis (rematch ≥ base at
half budget, all arms) — wrong lead, real bug was behavioral.
v4 = tip 86b47c9: orz REMATCH+cap1000 + fulfill-B cap0.8N + fulfill-C
errands-gated 0.6N + iron REACH + apply-cap fix, room rematch OFF. Cron next.
Room rematch retry (guarded) is BACK ON the table once v4 confirms room ~410.

## 7-04 afternoon — LEN_W hunt (SmartPath reverse-engineering)

Board gap decomposition after v4 projection (5.70): orz +0.205, maze-A +0.192,
room-A +0.103, fulfill-A +0.080, maze-B +0.074; rand-A we LEAD by 0.165.

**SmartPath sched progression smoking gun**: maze-A 107→114→146→162, orz
7795→9915 (+27%), room-A 440→508, fulfill-A 13260→13615 — ALL in the 07-02
sub pair; rand-A flat ~6.8k. One global scheduler change lifting exactly the
long/heterogeneous-task maps and not rand = short-task-first assignment bias.

**LORR_LEN_W** (sched-lenw f577d6b, binary rrb_lenw1): score = dh +
(cost−dh)·w/100 — up-weights service legs so cheap-to-finish tasks win ties.
Wired through greedy select (all 3 rank paths), Hungarian matrix, rematch
swap/steal (both sides weighted). Ranking-only; O(1) — half-budget law exempt.
Caveat: greedy ring-scan stops at first non-empty ring, so the rerank only
sees near tasks — RSCAN2 combo widens the pool (queued).

Batch (26 runs, --track sched, rrb_lenw1, owner sched-lenw):
maze-A w100/150/200 ×2 + w150+RSCAN2 ×2 + RM ×2; room-A w100/150/200 ×2 +
RMe8 ×2; room-B base/RM ×2; fulfill-B w100/150; orz w100/150.
Rematch RETEST rationale: the maze −13% "inversion" and room farm numbers
were all measured on binaries carrying the un-gated apply-cap bug.

## 7-04 evening — LEN_W refuted; deadhead tail is the real lead

Batch verdicts (rrb_lenw1/2, n in braces):
- **LEN_W refuted everywhere**: maze-A w100 n=12 {119–163} mean 148, w150/
  w200/RS2 inside band; room-A flat; orz w150 9720 vs w100 12814 (harmful);
  fulfill-B w150 −4%. SmartPath's jump ≠ short-task bias. Default stays 100.
- **Rematch rehabilitated** (fixed binary): maze RM {142,146,161,164} ≈ base —
  the old −13% was the apply-cap artifact; **room-B RM {959,1005} vs base
  {846,908} = +12% clean sep**. room-A eps8 flat. v5 candidate: room-gated
  rematch re-bake after v4 confirms room-A band at eval.
- fulfill-Areal under sched/base stack: 3453 vs eval 11754 — proxy broken for
  sched track too.
- **Deadhead tail quantified** (user dashboard spot): geodesic dh at assign,
  maze-A: p50 11, p90 36, p99 60–100, max 115 (32-wide map); realized ≈ 2×
  (mc=3; assign→open p90 211 ticks). Min-SUM Hungarian sacrifice + ring-scan
  starvation; assign_tau never gated the Hungarian path.
- **LORR_DH_CAP** (e246e4a, rrb_dhcap): forbidden-cost pairs above cap +
  agent_starve escape + forbidden-pair apply skip. Sweep: maze {15,25,40}×2,
  room-A {30,60}×2, room-B RM+cap40 ×2, bases ×2.

## 7-04 evening — sweep verdicts, v5 gate, rr sim-arg bug

Deadhead anatomy (user spotted far assignments on dashboard): maze-A
assign->open p50 ~50t/17mv, p90 ~200t/70mv, p99 ~400t/130mv, max 567-1563t.
Causes: min-SUM Hungarian sacrifice + pool pinned 75/50 + myopic rounds.

REFUTED (replicated pairs, base {150,155}): DH_CAP=24 refusal {131,134}
(idle never repaid — completion-driven reveal), TAU_FORCE k3/k6, DH_SQ 24/48,
LEN_W everywhere (orz 9720 vs 12814 = −24%, fB −4%, maze flat n=12),
CHAIN_H reservations (maze H12 n=6 flat; room-B H16 {601,602} = −30%
CATASTROPHIC, withholding tasks starves the cap system). SP's 7-02 lever
still unidentified after killing both hypotheses.

WIN: room-B rematch on fixed binary {959,1005} + v5 bake n=4 {956,971,1026,
1048} vs base {846,908}. sched-v5 (6406e6f) = sched-lenw tip + room-gated
g_small_rematch=1. room-A {405,424} no regression.

rr BUG (71c949c): --queue DROPPED --sim-arg — all queued "-t500" stress runs
(incl. 7-03 suite that "cleared" the rematch) ran FULL budget. Caught via
planner-return cadence (10-tick everywhere). Exoneration unaffected (probe
8265977 = independent). REAL -t500 room-B pair launched direct; v5 queues
only after it passes.

# LoRR 2026 Scheduler Track — Fourth-Round Expert Consultation

## How to read this prompt
You have advised this project across three prior rounds. This round is deliberately two-sided, and we ask you to hold both edges without letting either win by construction:

- Our team now leans toward a **CEILING** conclusion (scheduler-only score is near its practical maximum for us). **Do not simply ratify that.** We may be wrong, and we want the strongest available case that we are.
- **At the same time**, your central thesis from rounds 1–3 — that the leaders beat us by feeding the fixed planner a lower-contention workload via **admission / workload-shaping** — has been tested twice this round and did not confirm either time. We are not asking you to defend it reflexively. Revise it or defend it against the new data, explicitly.

Both hypotheses are on trial here at equal standing. Neither verdict is pre-decided in this prompt's voice; where we quote a number it is a measurement, not a ruling. Report every number below verbatim if you cite it. For each of your answers, state whether it **SUPPORTS** or **UNDERCUTS** the ceiling read.

## Fixed setting (unchanged across rounds)
- **Scheduler track.** We modify ONLY the task scheduler. The planner (windowed PIBT + Frank-Wolfe traffic-flow guide-paths) and the executor are the organizers' FIXED default, identical for every scheduler-track team.
- **Scoring.** 11 hidden scored instances; per-instance score = our_tasks / best_known_tasks; total = sum over instances. Leaderboard keeps each team's MAX total.
- **Why gaps are scheduler-reachable.** For two rows on the SAME (Scheduler) track, the best-known denominator cancels, so a between-scheduler-row gap is reachable by scheduler changes alone. (On a same-track comparison the normalizer cancels by construction; any "it's just the normalizer" reading therefore requires the two rows to differ in something other than the normalizer.)
- **Same-planner leaders (the gap we are chasing).** orz 0.715 vs our 0.385 (~1.86x); fulfill-C 0.47 vs our 0.20 (~2.35x).
- **Our locked best is now 5.012.** Stakeholder REQUIRES ~5.5.
- **Levers that have EVER translated officially across 4 rounds** (all in the DENSITY / active-agent-count family): orz WIP cap (+0.098), room WIP cap (+0.150), room WIP-fraction decouple/tuning (+~0.04–0.06).
- A GLOBAL WIP cap HURTS: warehouse −38%, random −34% (local).

## Round-3 recommendations and their MEASURED OUTCOMES
Your round-3 verdict was: **NOT a ceiling**; the leaders feed the fixed planner a **lower-contention workload** via locality-preserving / queue-capped **ADMISSION**, complementary to the planner. Two committed actions followed. We report the outcomes below as measurements; how strong each is as evidence is itself contested, and we flag the confounds inline so you can weigh them yourself rather than inherit our weighting.

### 1. Fulfill station/aisle queue-capped admission (your #1 lever)
You called this the largest gap and argued "warehouse stations are REAL service queues, not the arbitrary pockets that made orz balancing fail." We built it exactly: warehouse-gated; per-region dropoff queue; cap = capk × (region free cells); a capped convex soft price plus hard-deferral of YOUNG tasks away from an over-cap destination station, with an old-task age override.
- Local (uncongested example): neutral, 0 errors, feature confirmed active.
- SUBMITTED to the official (congested) set. **RESULT: fulfill net moved negative.**
  - fulfill-C 0.198 → 0.185
  - fulfill-A 0.441 → 0.396
  - fulfill-B 0.301 → 0.316 (note: this instance IMPROVED)
  - fulfill net ≈ **−0.03**
- The expected **+0.03–0.06 on fulfill-C did not appear; it moved slightly the other way.** We flag, but do not assert as settled, that this resembles the same destination-crowding failure mode you predicted warehouse would avoid.
- **Weight-of-evidence caveat (ours):** this is a SINGLE submission at a SINGLE parameter (capk=0.5), with NO variance estimate and no local congested reproduction (the official set is not inspectable). The result is split-sign (B up, A and C down). Given the variance this map family shows on IDENTICAL code (see below, room-A +0.158 between identical-code submissions), a net −0.03 across three instances is within the demonstrated one-draw band. Building one instance faithfully is not the same as sweeping the design/parameter space. Correct status: "did not show the predicted gain; net slightly negative; n=1; not a swept refutation."
- (Total still reached 5.012, but from a favorable room/maze VARIANCE draw + the room lever, NOT from station admission — do not read the total rising as partial vindication of this lever.)

### 2. TCPI — Topological Cut Pressure Intervention (your discriminating test for whether orz cut-admission is alive)
We ran the PASSIVE TRACE. We reconstructed every agent's actual trajectory from the output's actualPaths (this required decoding a counter=3 "each discrete action takes 3 ticks" mechanic to place positions correctly; validated: makespan matches, and ~86% of forward moves land on free cells — so ~14% of forward moves are not cleanly accounted for). Per free cell we measured **stall_fraction = wait-ticks / occupancy-ticks**, bucketed by cell **WIDTH** (min free-run through the cell; width ≤ 2 = a gate/pinch).
- width 1 (narrowest gates): stall **0.168** (LOWEST)
- width 2: **0.276**
- width 3–8: **0.34–0.42**
- width 9: **0.512**
- width 10 (widest/open): **0.653** (HIGHEST)
- NARROW (w ≤ 2) = **0.220** vs WIDE (w ≥ 3) = **0.602**, ratio **0.37x**.

The raw sign is inverted relative to the cut-congestion hypothesis: agents stall LEAST at gates/cuts and MOST in open areas. Under your own round-3 TCPI decision rule ("ceiling favored for orz if cut load does not predict delay"), the inverted sign would point toward near-ceiling for cut-admission.

- **Weight-of-evidence caveat (ours), and this is the load-bearing one:** the stall_fraction is computed over ALL agents, including WIP-PARKED surplus. We cap active agents at 0.67n; the planner parks surplus/un-tasked agents in safe OPEN cells and never in gates. So parked idle agents are placed in open cells BY CONSTRUCTION, which mechanically inflates open-cell stall and deflates the ratio. **The direction of this confound is the SAME as the observed effect — the confound alone could produce the entire result.** The 0.37x is therefore a biased estimator of the active-agent quantity the hypothesis is actually about, on top of the ~14% unaccounted reconstruction error. We hold the actualSchedule (which task each agent holds each step) and CAN re-run the trace over task-holding agents only. **We have NOT done this yet.** Until we do, TCPI has not cleanly discriminated anything — treat it as inconclusive, not as confirmation of ceiling.

## Other new data
- **NEW MAX 5.012** came from the room WIP decouple + a favorable variance draw: room-A 0.418 → 0.576, room-B 0.654 → 0.715. The room code is IDENTICAL to the prior 0.443/0.668 submission, so the jump is **VARIANCE, not config.** This cuts both ways: (a) our headline 5.012 is partly luck, so our expected score is below 5.012 and the true distance to any ceiling is larger than it looks; and (b) unfavorable draws are equally possible, so single-submit results like the station −0.03 are themselves noisy.
- **Room fraction fine-tune** (validated via a team-size sweep): 0.28 beats the shipped 0.40 by +12%/+9% at n=150/250, monotone lower-is-better → shipped 0.28. This is a FRESH real gain inside the only family that translates — the working direction still had slack as of round 4, which argues against a hard ceiling at exactly today's number.
- Your round-3 model update ("the scheduler objective is congestion-CAPACITY DISPATCH, not distance-min") is consistent with exact-distance having HURT (−9.6%, clustering). The ADMISSION levers you prescribed FROM that model did not confirm on either map (see the two caveated outcomes above).

## Full falsification ledger (4 rounds)
- **Translated officially:** orz WIP, room WIP, room decouple/tuning (all DENSITY / agent-count), and room-fraction 0.28 (fresh, this round).
- **Falsified or regressed (DISTANCE-metric and BALANCING levers):** exact distance (−9.6%); Manhattan (−4.7%; ALT is a sweet spot); region-grid contraflow; geometric CIATAG; uncapped stall-cost; min-cost-flow / Hungarian (latency); RCSP straight-line route penalty (−2.5 / −7.8 / −12.7%); pocket-BALANCING (−42% uncapped / neutral capped); intra-pocket LOCALITY (neutral); adaptive / move-rate WIP controller (noise).
- **Admission family (tested this round, both caveated):** fulfill STATION admission (net −0.03, n=1, split-sign, within variance); orz CUT-admission (TCPI raw sign inverted, but confounded by WIP-parking in the same direction as the effect, active-agent re-trace not yet run).
- **NEVER ENTERED (no lever tried):** task ORDERING / release-timing / batching; assignment CADENCE (re-assignment frequency); LOOKAHEAD-horizon; DWELL / hold management. "Every non-density lever is falsified" would be inaccurate — the timing/cadence/lookahead/dwell families have not been tested at all.
- Determinization for clean common-random-numbers was NOT achievable (async noise is intrinsic).

## Two interpretations — presented at EQUAL strength
**(I) CEILING.** Two admission tests this round produced no confirmation (one weak-negative at n=1, one confounded-inverted signal). Across 4 rounds every DISTANCE-metric and BALANCING lever is falsified. The only family that translates is DENSITY (WIP). One reading: the leaders' 2x is a normalizer/planner-flavored artifact or a technique that our building + expert advice has not reproduced — with the standing objection that on the same track the normalizer cancels, so this reading owes an account of what else those rows differ in. A ceiling near current best is one live possibility; we deliberately do not quote a number for it in this prompt, and ask you to adjudicate where it sits.

**(II) NOT-YET-DONE.** Neither admission test is a clean refutation: the TCPI has an un-removed WIP-parking confound pointing the same way as its result, and the station test was one blind config (capk=0.5) at n=1 on an unvalidatable map, within the demonstrated variance band. Density/WIP tuning produced a fresh real gain this round (0.28), so the working family is not saturated. Whole families were never entered: task ORDERING / release-timing / batching; assignment CADENCE; LOOKAHEAD-horizon; DWELL management. A lever provably exists — same-planner leaders sit at ~2x, and on the same track that gap is scheduler-reachable by construction.

## Questions
For **each** of (a)–(d), state explicitly whether your answer **SUPPORTS** or **UNDERCUTS** the ceiling read.

**(a) The thesis under its own test data.** Your admission / workload-shaping thesis was tested twice this round: fulfill station admission moved net −0.03 (n=1, split-sign, within variance), and orz cut-admission showed an inverted TCPI sign (confounded by WIP-parking in the same direction as the effect). Taking the confounds at face value: does this data **falsify** the thesis, or is there a **specific formulation** that survives? If something survives, name it exactly and explain why these two outcomes — at their actual evidential strength, not overstated — do not kill it. If nothing survives, say so plainly, and note that we would rather hear that than a formulation kept alive on hope.

**(b) The one clean test we can still run.** We can re-run the TCPI trace on ACTIVE (task-holding) agents only, removing the WIP-parking confound; we hold actualSchedule. BEFORE we spend the effort, commit to the decision rule IN ADVANCE so the result cannot be rationalized after the fact: what EXACT active-agent signature would **revive** cut-admission versus **confirm** diffuse-density-only (WIP-addressable)? Give a concrete pass/fail stated as thresholds on the active-agent stall-by-width curve (or whatever quantity you specify), including what the width-1/width-2 vs wide buckets must show to count as a pass.

**(c) The honest ceiling question.** Given 4 rounds in which every DISTANCE-metric and BALANCING lever is falsified, two admission tests this round did not confirm, and two of your own prior predictions (exact distance would help; station admission would help) did not translate — is scheduler-only ~5.5 achievable for THIS team?
- If **YES**: name the SINGLE lever that survives ALL of the above evidence, and state its FIRST falsifying test.
- If **NO**: say so plainly, and explain why the same-planner leaders' ~2x does NOT contradict a ceiling for us. Be specific about which mechanism you mean — normalizer artifact (and how, given it cancels on a same-track comparison), hidden/different team sizes, or a paradigm outside our reach.

**(d) A fundamentally different paradigm.** Is there a scheduler paradigm we have NOT tried — NOT distance, NOT congestion admission, NOT WIP — e.g. task ordering / release-timing / batching / assignment cadence / lookahead / dwell management (or something we have not named)? Rank the untried families by probability of a LARGE (> noise) effect. For the top-ranked family, give a concrete first experiment and the specific large-effect signature that would confirm it is real.

## Ground rules for your answer
- Anchor to the verbatim numbers above; do not invent instance names or values.
- Do not assume you can see the hidden instances or add planner-side changes — scheduler-only.
- Where two readings fit the same data, say so rather than resolving it by preference. Do not treat the −0.03 or the 0.37x as settled facts; each is one measurement with an identified, unquantified confound whose direction we have named.
- We would rather hear "this is a ceiling and here is why the 2x argument fails for us" than a fifth lever that fails on submission. Equally, we would rather hear "here is the specific thing you have not tried and why it survives every falsification" than a premature ceiling. Give us whichever the evidence actually supports — and if the evidence is genuinely balanced, say that and tell us the single cheapest test that would break the tie.
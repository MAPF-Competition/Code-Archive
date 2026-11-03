# Lookahead scheduler — data analysis REVIEW (results lens)

Reviewer pass over `analysis/data.md`. Every number re-derived from the CSVs in
`solution/readme/scheduler/loop/` and every code citation opened in source. Verdicts
and corrections below; raw re-derivations in each section.

**Headline: the +5.62% median reproduces exactly, and the qualitative story (congestion
untouched, service-latency lever, rand-C carries it, room collapses, fulfill is noise) is
SOUND. Three quantitative details are wrong and one recommendation is internally
inconsistent — corrected below.**

---

## Reproduction status (what I re-ran)

`lookahead_confirm_medians.csv` encodes 3 reps × {pct0,pct15,pct20} in the `planner type`
label (`CONFIG[dummy_rep=N,topk_hungarian_lookahead_pct=P]`). Two aggregation conventions
matter and the analyst mixed them:

- **per-column median** — median of the 3 reps independently for *each* column.
- **median rep** — pick the rep whose `finished tasks` is the median, read *all* of that
  rep's columns from that one row.

The group totals and per-map contributions use median-of-finished (both conventions agree
on finished). The secondary-metric tables (§4) and correlations use the **median-rep**
convention. This is the source of the one real numeric error (see Finding 2).

Confirmed exact: group totals (simple +0.6%, tunnel +6.0%, maze-A/B+room-A/B+rand-A/B/C/D +5.7%, **TOTAL +5.62%**),
per-map shares (rand-C +63.2%/+13.1%, rand-A +17.8%/+5.1%, maze-B +17.9%, tunnel-16
+28.4%, room-A −1.7%), separation test (only rand-C separates), robustness band
(rep-matched +2.83/+4.61/+5.94, WORST +4.83, MEDIAN +5.62, BEST +2.98), all fulfill-A
K-sweep numbers, room high-pct collapse, CV table, queue_depth deltas, scheduler-time
inflation, `reassignment_rate=0` everywhere. Code citations (lines 113-184, 187-219,
727-732; `SCHEDULER_ENABLE_REASSIGN` at scheduler_dispatch.cpp:127) all accurate.

---

## Finding 1 — Lookahead does not move congestion (CONFIRMED)

**Verdict: confirmed.** Re-derived under median-rep convention:
`mean |Δ congestion_share| = 0.0038, max = 0.0156` (matches exactly), corr(baseline
congestion, gain%) = +0.190 (matches), corr(Δcongestion, gain%) = −0.365 (matches).
rand-C 0.917→0.919, maze-B 0.984→0.972 confirmed. Non-room baseline congestion range
0.666–0.984; room uniquely 0.435/0.517. No assignment-policy change in the entire sweep
moves congestion. Bottleneck is execution-congestion, untouchable by the scheduler.

Minor: §1 prose says "idle share ≤6% everywhere" — actual max idle_agent_share is **0.105**
(one tunnel map). Does not affect the conclusion (idle is small, robots are busy-but-slow).

**Importance 4** — load-bearing for the whole strategic conclusion, fully verified.

---

## Finding 2 — Mechanism is service-latency, corr cited as −0.612 (CORRECTED)

**Verdict: corrected.** The *conclusion* (lookahead's lever is service latency, not
congestion) is robust. But the cited statistic is mislabeled and not reproducible as
written.

The report writes `corr(Δavg_service_ticks, gain%) = −0.612`, implying a correlation of
the **absolute** service-ticks delta. That does not reproduce under any convention:

| computation | Pearson | Spearman |
|---|--:|--:|
| absolute Δsvc, per-column-median | −0.723 | −0.735 |
| absolute Δsvc, median-rep | **−0.306** | −0.708 |
| **relative Δsvc%, median-rep** | **−0.612** | **−0.761** |
| relative Δsvc%, per-column-median | −0.846 | −0.789 |

The reported −0.612 / −0.759 is the **relative** Δsvc% under the median-rep convention
(Spearman −0.761 ≈ −0.759, rounding). So the number is correct *as computed* but the label
"Δavg_service_ticks" should read "**relative change in avg_service_ticks (%)**". The
absolute-Δ Pearson is only −0.306 (the −0.612 is not "the" correlation — it is convention-
and-scaling-specific). The mechanism survives every convention (Pearson −0.31..−0.85,
Spearman −0.71..−0.79 all strongly negative), driven heavily by a few high-leverage points
(simple-8 Δsvc%≈+1224 at gain 0%, tunnel-26 +313% at gain −15.5%). Spearman is the honest
headline.

Per-map specifics: rand-C svc 1191→1112 (−6.7%), rand-A 1735→**1618** (−6.7%, report
correct), tunnel-16 625→518 (−17.2%), tpa rand-C 7.30→8.26 — all reproduce under
median-rep. Code-verified: claimer's framework assignment is reverted at
`topk_hungarian_greedy_scheduler.cpp:727-732` (`desires[r] = robots[r].task_id`), endpoint
positioning + remaining-path offset at lines 168-170. The "earlier-availability" framing is
correct.

**Corrected note:** rewrite the citation as "corr(Δservice_ticks **%**, gain%) = −0.61
(Pearson, median-rep) / Spearman −0.76". Lead with Spearman; drop the implication that
−0.612 is the unique Pearson.

**Importance 3** — conclusion solid, but the specific statistic is convention-fragile;
downgraded for the mislabel.

---

## Finding 3 — +5.6% carried by rand-C+rand-A (CORRECTED — pct-fragile)

**Verdict: corrected (true at pct20, but the analyst missed that it INVERTS at pct15).**

At **pct20** the contribution shares reproduce exactly: rand-C +1439 (63.2%), rand-A +406
(17.8%), together 81.0%; only rand-C separates (min pct20 reps 11947 > max pct0 reps
11793); rand-A peaks at pct15 (mean 8758) not pct20 (8334). All confirmed.

**What the analyst missed:** at **pct15 the carrier flips entirely.** Re-derived per-map
contribution to the pct15 aggregate gain (+813, +2.01%):

| map | Δ@pct15 | share@pct15 | Δ@pct20 | share@pct20 |
|---|--:|--:|--:|--:|
| rand-A | +650 | **+80.0%** | +406 | +17.8% |
| maze-B | +166 | +20.4% | +109 | +4.8% |
| **rand-C** | **−218** | **−26.8%** | +1439 | +63.2% |

rand-C is **negative** at pct15 (10955→10737 median; reps do NOT separate, min pct15
10511 < max pct0 11793). So the single map that produces the entire +5.6% headline is the
map that LOSES at pct15. The headline rests on rand-C landing high at exactly pct20. This
makes the "carried by rand-C" framing even more important than stated — and tightly
coupled to the pct=20 choice.

**Corrected note:** keep "report as a rand-A/rand-C optimizer", but add the critical caveat
that **rand-C's sign is pct-dependent** (negative at pct15, +63% at pct20). The +5.6% is
not robust to a ±5pp shift in pct on its dominant map.

**Importance 4** — corrects a material omission that bears directly on pct selection.

---

## Finding 4 — Robustness band +2.8..5.9%; pct15 "safer" (CORRECTED)

**Verdict: corrected.** The band reproduces exactly (rep-matched +2.83/+4.61/+5.94, MEDIAN
+5.62, BEST +2.98, WORST +4.83). Two corrections:

**(a) Cross-run rand-C is NOT optimistic at +13.1% — it is ~+12.9%, nearly dead-on.** The
report's §2d lists "12454" among the rand-C baselines, concluding the CSV's +13.1% is "on
the lucky side" and cross-run is "~+11%". But 12454 is the `pct10,queue_depth=1` row in
`queue_depth_x_pct.csv` — a **lookahead-ON** run, not a pct0/k0 baseline. Removing it:

- true baselines (pct0/k0 only): 11950, 11620, 11683, 10955, 11793, 10451 → mean 11409
- pct20 clean (joint/qd1/ow1 + confirm×3): 14069, 12756, 13612, 11947, 12394, 12515 → mean 12882
- **cross-run estimate = +12.9%**, essentially the same as the confirm-CSV's +13.1%.

So the confirm-CSV +13.1% on rand-C is **well-supported, not lucky**. The report
understated it by polluting the baseline cloud with a lookahead-on run.

**(b) The "pct15 safer" recommendation is internally inconsistent with the rand-C story.**
At pct15, rand-C is **negative** (Finding 3); the aggregate +2.0% is carried by rand-A. So
"pct15 safer" trades away the one map (rand-C) that has a separating, cross-run-confirmed
+13% signal, in exchange for a smaller aggregate that rests on rand-A (which does *not*
separate). pct15 is "safer" only in worst-case-aggregate terms; it abandons the most solid
per-map result. This should be stated as a genuine tension, not a clean recommendation.

**Corrected note:** band +2.8..5.9% central ~+4.5% stands. But (i) rand-C +13% is honest,
not optimistic; (ii) pct15 is NOT unambiguously safer — it sacrifices rand-C's separating
signal. The pct15-vs-pct20 choice is a real fork: pct20 maximizes the one clean win at the
cost of fragility; pct15 maximizes worst-case aggregate at the cost of the clean win.

**Importance 3** — band is right; both sub-claims needed correction.

---

## Finding 5 — room loses (low-congestion + tight supply) (CONFIRMED)

**Verdict: confirmed.** Exact: room-A/B uniquely congestion_share 0.435/0.517. room-A
pct0→pct100 finished 1424→1125 (−21.0%), svc 1011→1598 (+58.0%), tpa 7.12→5.62. room-B
715→546 (−23.6%, report "−24%"). rand-C at pct100 svc +6.5% (report +6.6%). The asymmetry
is congestion-bound + free-robot-slack, not open-vs-narrow. Over-claiming starves the few
free robots. Code: `preclaim_queue_chains` marks `task_to_robot[best_t]=r`
(scheduler line 213) so free robots skip reserved tasks — verified.

**Importance 4** — fully verified, anchors the pct-ceiling recommendation.

---

## Finding 6 — fulfill-A K1000 "−1.4%" is noise (CONFIRMED)

**Verdict: confirmed.** Exact: K1000 −1.42%, K2000 −0.27%, K4000 +0.27% (non-monotone);
two K=0 baselines 9702 vs 9737 (0.36% noise floor); svc 4426→4551, congestion flat 0.931;
9-scheduler spread 9392–9835 (4.7%), TOPK 9835 vs DEFAULT 9792 = +0.4%. fulfill-A is a
scheduler-wash. The "fulfill regression" is not a confirmed blocker.

**Importance 2** — correct, but low stakes (it removes a non-blocker).

---

## Finding 7 — Small-agent maps unreliable (CORRECTED — mislabeled evidence)

**Verdict: corrected.** The conclusion (single-run per-map deltas on tunnel/maze/simple are
noise; require ≥3-rep medians) is correct and the CV table is exact (tunnel-16 16.6%
[305/349/451], simple-5 9.3%, tunnel-24 8.8%, maze-B 8.0%).

**Error:** the evidence calls the adaptive-CSV numbers "**same-config swings**" — "same-
config swings: tunnel-14 −32.9%, tunnel-16 +41.1%, tunnel-24 −48.2%, simple-6 −31.1%". They
are NOT same-config. `lookahead_adaptive_pct_freetasks.csv` has **zero** duplicate
(scenario, pct) rows (verified: 0/145 combos repeat). The cited percentages are
**pct0→pct20 single-run deltas** (e.g. tunnel-14 474→318 = −32.9%; tunnel-16 336→474 =
+41.1%; tunnel-24 199→103 = −48.2%; simple-6 132→91 = −31.1%). So they are *different*-
config single-run deltas, not replicate noise.

The methodological point actually gets *stronger* when stated correctly: within one
single-run pct sweep, tunnel-14 goes 474→463→**247**→441→318 across pct={0,2,5,10,20} and
tunnel-24 holds 199→199→199→196→**103** — non-monotone craters/recoveries that a genuine
pct effect could not produce. And tunnel-16's single-run pct20 (474, the high) is the
*inverse* of its confirm-medians pct20 (mid of 448/402/449). These are noise signatures.

**Corrected note:** relabel as "single-run pct0→pct20 deltas on these maps swing ±30-48%
non-monotonically" (NOT "same-config swings"). The conclusion is unchanged and arguably
reinforced.

**Importance 3** — conclusion solid, evidence label materially wrong.

---

## Finding 8 — Scheduler time inflates 3-5× (CORRECTED — peak risk is pre-existing)

**Verdict: corrected.** The avg-time numbers are exact: rand-A 3.255→17.505 ms (+438%),
rand-C 4.639→17.308 (+273%), room-A +60%, maze-B +55%, tunnel-16 +41%.

**What the analyst missed:** the **peak** solve time — the thing that actually risks a
budget overrun — is already high at baseline and is **not made worse** by lookahead.
`scheduler.dispatch.solve_ms_max` (median-rep): rand-C **452.0 → 443.4 ms** (pct0 → pct20,
essentially flat), rand-A 131.4 → 130.0 ms. What inflates is the *average* solve
(rand-C avg 3.84 → 16.55 ms) — i.e. lookahead raises the sustained per-tick cost, but the
worst-case spike was already 452 ms at baseline (a pre-existing artifact, likely a
first-tick HM/matrix build, unrelated to lookahead). rand-C's `plan budget (ms)=900`, so
even the 452 ms peak is within budget; rand-A budget 250 ms vs 131 ms peak.

**Corrected note:** frame the risk as **sustained avg cost** (3-5× higher matrix build),
not peak. The peak (solve_ms_max) is dominated by a baseline spike that lookahead does not
worsen. Monitor `scheduler.dispatch.solve_ms_avg` under the submission budget, not max.

**Importance 2** — latent/low at current budgets; the correction sharpens what to monitor.

---

## Findings the analyst MISSED

**M1 (folded into Finding 3, but worth standalone emphasis): the result is a pct-knife-edge
on one map.** rand-C is the sole separating map AND the sole carrier of the headline AND
negative at pct15. No other map both separates and contributes materially. The honest
framing of the whole arc is: *"a single-map (rand-C) +13% that appears at pct≈20 and
vanishes/inverts at pct≈15, plus a diffuse rand-A signal that does not separate."* This is
weaker than "+5.6% positive on all groups" suggests — the group-level positivity is an
aggregation of mostly-overlapping per-map distributions plus one knife-edge win.

**M2: pct=20 is past rand-A's optimum AND is rand-C's lucky point — they don't co-optimize.**
rand-A peaks at pct15 (8758 vs 8334 at pct20); rand-C needs pct20 (negative at pct15). The
two carrier maps want *different* pct. A single global pct cannot be optimal for both; the
+5.6% at pct20 is rand-C-optimal and rand-A-suboptimal. This is the real reason there is no
clean pct choice — not just "fulfill is a wash".

**M3: cross-run rand-C response is non-monotone**, which weakly undercuts a "more lookahead
strictly better on rand-C" mechanism: adaptive run 11950(p0)→11831(p10)→14069(p20);
highpct run 11683(p0)→...→10934(p80)→13676(p100) with dips. The within-confirm pct20
separation is real, but the cross-run pct response is bumpy enough that the *magnitude* at
any single pct carries run-noise. Direction (positive) is robust; the exact +13% is the
right central estimate but with wide run-to-run scatter.

---

## Net assessment

The strategic conclusions are **correct and well-supported**: (1) congestion is the
untouchable bottleneck; (2) lookahead's lever is service latency / earlier availability;
(3) the win is concentrated and rand-driven; (4) room/low-congestion regimes must be gated
away from high pct; (5) fulfill is a scheduler-wash; (6) don't ship queue_depth≥2 or
offset_weight>1. Recommend keeping lookahead on at pct≈15-20 with the explicit
understanding it is a rand optimizer worth ~+4-5% aggregate.

Three numeric/label fixes (Findings 2, 7, 8) and two recommendation tensions (Findings 3,
4) should be folded in. The single most important correction is **M1/Finding 3**: the
+5.6% headline is a pct-knife-edge on rand-C, negative at pct15 — materially more fragile
than the original framing conveyed. Conversely, the report was unfairly pessimistic on
rand-C's cross-run estimate (Finding 4a): +12.9%, not "lucky +13.1% vs honest +11%".

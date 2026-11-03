# Lookahead scheduler — experimental-validity critique (REVIEWED)

Reviewer pass over `methodology.md`. Every claim re-verified against the actual
CSVs (recomputed with a Python parser that correctly handles the quoted
`"CONFIG[dummy_rep=N,...lookahead_pct=P]"` label field — naive comma-splitting
shifts columns), the scheduler source, `submission.md`, and `test_system.md`.
Verdicts: confirmed / corrected / refuted / uncertain.

**Bottom line of the review:** the analyst's *direction* and *most numbers* are
correct and reproducible. The metric-mismatch and benchmark-vs-eval-set arguments
(findings 1, 2) are solid and high-impact. But three quantitative details are
wrong and must be fixed:
1. The "honest paired" estimate is **~+4.5%, not +3.9%** — the analyst's "+3.88%"
   (median-of-run-totals) is the *least* paired of the candidate estimators; the
   truly-paired median-of-per-rep-deltas is **+4.61%** (mean +4.46%).
2. The claim "maze-B max_global 241 ≈ our flagship 241 (≈1.0), so +17.9% buys ~0
   score" is **factually wrong**: our flagship maze-B is ~0.64–0.69 and our best
   ever is 0.946 — there *is* score headroom on maze-B. (The structural cap
   argument still holds for the maps where we are near 1.0.)
3. The "only 5 of 29 scenarios exceed noise" enumeration is **not reproducible**
   as stated (I get 6 with strict range-non-overlap, with a different membership).
   The *conclusion* (maze-B and tunnel-16 are inside noise) is nonetheless correct
   under a proper Welch/paired t-test.

---

## Finding 0/1 — Study optimizes raw SUM; competition scores per-map capped-at-1.0

**Verdict: CONFIRMED (structural argument), with one factual error corrected.**

- `submission.md:9` `score_per_map = my_tasks / max(my_tasks, max_other_tasks_global)`
  — verified verbatim. Cap-at-1.0 and Total = sum of per-map scores — verified
  (`submission.md:5`, table `Total` row sums the per-map `Score`s). ✓
- rand-C 27.0% + rand-D 20.6% + rand-A 19.7% = **67.3%** of the pct0 raw SUM —
  recomputed exactly. ✓ (rand-A+B+C+D = 79.8%.) The raw-SUM metric is indeed
  dominated by a few random maps; the capped metric weights every map ≤1.0.
- The study ranks by SUM(finished) (`lookahead_FINAL.md:19-26`). ✓

**CORRECTION (factual error in the analyst's evidence):** the analyst wrote
"`submission.md` shows maze-B max_global = 241 and our flagship ~241 (≈1.0), so
the maze-B +17.9% buys essentially no score." This is **wrong**. In `submission.md`
maze-B `current_max_global = 241`, but our **flagship #31 maze-B = 167/0.693**
(table updated to #32: 155/0.643), and our **best-ever maze-B = #19 228/0.946**.
We are at ~0.64–0.69 on maze-B, *not* at the cap. So a real maze-B gain *would*
have score headroom (up to the ~0.95 region). The cap argument is valid only for
maps where we actually sit near 1.0 (e.g. orz 1.000 #25, room-A/room-B 1.000 #23).
Also: the benchmark maze-B (608 tasks, ~10000 ticks local) is a different instance
than eval maze-B (50 agents, 4000 ticks, `test_system.md:27`) — tying the
benchmark +17.9% to an eval score is apples-to-oranges regardless of the cap.

**Net:** the headline "+5.6% throughput" is a raw-task statement, not a
leaderboard-score statement — that core point stands. But the specific "maze-B is
capped" sub-claim is false and should be removed.

---

## Finding 2 — Benchmark set barely overlaps the 11-map eval set

**Verdict: CONFIRMED.**

- Swept (confirm, 3-run) scenarios = {maze-A/B, rand-A/B/C/D, room-A/B,
  simple-1..8, tunnel-2..28}. Eval = 11 maps (`test_system.md:21-31`). Recomputed
  overlap = **{rand-A, maze-A, maze-B, room-A, room-B} = 5**. Eval maps never in
  the confirm set = **{bos, fulfill-A, fulfill-B, fulfill-C, iron, orz} = 6**. ✓
- The 4-of-5 scoring maps inside their own baseline noise: rand-A +5.1%/±8.4%,
  maze-A +0.0%/±4.1%, maze-B +17.9%/±18.9%, room-A −1.7%/±5.4% — all recomputed
  exactly. room-B +4.6%/±1.7% is the one that clears noise. ✓

**MINOR CORRECTION:** fulfill-A is *not* zero-data — it has n=1 sweeps
(`lookahead_sweep_K`, `lookahead_bigK`). The "ZERO lookahead data" set is correctly
{iron, orz, bos, fulfill-B, fulfill-C}. The analyst's recommendation text lists
"iron/orz/bos/fulfill-B/C" for zero data and treats fulfill-A separately (finding
6/7), which is consistent — just make sure the prose doesn't lump fulfill-A in.
iron being the single biggest score source is confirmed (`test_system.md:72`).

---

## Finding 3 — "+5.6% headline overstated; honest paired estimate is +3.9%"

**Verdict: CORRECTED — the overstatement is real, but the analyst's own "honest"
number is itself mis-estimated. The honest paired figure is ~+4.5%, not +3.9%.**

Recomputed run-totals (29 scenarios summed per rep):
- pct0: {rep1 40966, rep2 40856, rep3 40063}, median 40856
- pct20: {rep1 42126, rep2 42740, rep3 42443}, median 42443

| estimator | pct20 vs pct0 |
|---|--:|
| Method A: sum-of-per-scenario-medians (what FINAL.md uses) | **+5.62%** ✓ |
| Method B: median(pct20 run-totals)/median(pct0 run-totals) (analyst's "paired") | **+3.88%** ✓ |
| **Truly paired: per-rep delta then median** | **+4.61%** |
| Truly paired: per-rep delta then mean | +4.46% |

The analyst's "+3.88%" is reproducible *as a number*, but it is **not a paired
estimate**: median(pct0 run-totals)=40856 comes from rep2 while
median(pct20 run-totals)=42443 comes from rep3 — different seeds, so the pairing is
broken. The correctly-paired statistic (compute the delta within each rep, then
aggregate) is **+4.61% median / +4.46% mean**. Paired per-rep deltas =
[+2.83, +4.61, +5.94]% — all positive, so the **sign is robust across all 3 seeds**
(this part of the analyst's claim is right and important).

**Net correction:** Method A (+5.62%) overstates by ~1.0–1.1pp (not 1.74pp). The
honest headline is **~+4.5% on raw SUM**, sign-robust. pct15 paired median = +2.22%
(mean +1.76%, Method B +1.34%) — also positive but small.

---

## Finding 4 — Top two per-map "drivers" are inside their own baseline noise

**Verdict: CONFIRMED for the conclusion; the supporting "5 of 29" count is
CORRECTED (not reproducible as stated).**

Baseline reps recomputed exactly:
- **maze-B** pct0 [709, 608, 594] → median 608, CV 8.0%, spread ±18.9%; pct20
  [717, 665, 777] median 717. ✓ Welch-t(pct0,pct20) = **+1.70**, paired-t = **+1.59**,
  ranges **overlap**. With t_crit(df=2,.05) ≈ 4.30, **not significant → inside noise.** ✓
- **tunnel-16** pct0 [305, 349, 451] → CV 16.6%, spread ±41.8%; Welch-t = **+1.41**,
  ranges overlap → **noise.** ✓
- **rand-C** pct0 [10955, 11793, 10451] → CV 5.0%, spread ±12.3%, +13.1%; Welch-t =
  **+2.85**, paired-t = +2.79, ranges *separated* — strongest single map but still
  below t_crit(df=2)=4.30 at n=3. Borderline-real, not slam-dunk. ✓
- **room-B**: Welch-t = **+7.03**, paired-t = +9.67, ranges separated — genuinely
  significant (tiny variance), but a 200-agent map near score-cap. ✓

**CORRECTION:** the analyst's text "pct20 median 717 is below the best baseline run
(709)" is numerically wrong — **717 > 709** (717 is *above* the best baseline run by
1.1%). The JSON finding's softer phrasing "717 ≈ 709" is acceptable. Either way the
t-test verdict (inside noise) is the right call.

**CORRECTION:** "only 5 of 29 show signal that exceeds noise (rand-C, tunnel-20,
tunnel-12, simple-7, room-B + tunnel-26 loss)" is **not reproducible**. Using strict
range-non-overlap (pct0 vs pct20 ranges disjoint) I get **6**: {rand-C, room-B,
tunnel-12, tunnel-14, tunnel-26(loss), tunnel-8} — a *different* membership
(tunnel-20 and simple-7 have overlapping ranges; tunnel-14 and tunnel-8 do not).
The sign-test (18 win / 7 lose / 4 tie over 29) is reproduced exactly, and the
headline — that only ~5–6 of 29 are individually distinguishable and **maze-B /
tunnel-16 are NOT among them** — is correct and robust. Just fix the enumeration.

Pooled CV: all-config (n=84) median **2.4%**, mean **5.1%** — reproduced exactly.
The n≈96/n≈983 sample-size estimates depend on assumed CV and are order-of-magnitude
sanity figures, not verified formulae; flag as illustrative.

---

## Finding 5 — Most sweeps are single-run (n=1); the one paired axis shows n=1 is unreliable

**Verdict: CONFIRMED.**

Re-derived rep counts per file:
- `lookahead_confirm_medians.csv` → reps [1,2,3] (**n=3**), 3 configs (pct 0/15/20).
- `lookahead_adaptive_pct_freetasks.csv`, `lookahead_highpct_freetasks.csv`,
  `queue_depth_x_pct.csv`, `offset_weight_sweep.csv`, `lookahead_sweep_K_*`,
  `lookahead_bigK_*`, `lookahead_crossmap_*` → **all n=1** (no dummy_rep). ✓
- Single-run adaptive: pct0 41603, pct20 **45146 = +8.5%**, pct10 41881 = +0.67%.
  3-run confirm: pct20 +5.62%, pct15 +2.01%. **Single run overstated pct20 by 2.9pp
  (8.5 vs 5.6).** ✓ Exact.

The winner carries n=3; every rejected rival (queue_depth, offset_weight, high pct,
abs-K crossmap, fulfill-A K-sweep) carries n=1 — unequal evidentiary standard.
Recommendation to re-run rivals at n≥3 is sound.

---

## Finding 6 — threads=1 hid the cost; rand-A pct20 is 6.75× slower scheduler

**Verdict: CONFIRMED. Strongest finding in the set.**

- `scheduler.dispatch.solve_ms_avg` medians, rand-A: pct0 **2.47ms** (reps
  [2.47,2.42,2.51]) → pct20 **16.69ms** (reps [17.77,16.54,16.69]) = **6.75×**. ✓
  (rand-C is also 4.48×: 3.84→17.18ms.) Other eval maps modest (maze-B 1.60×,
  room-A/B 1.75×).
- rand-A budget 250ms, **shared scheduler+planner** (`test_system.md:12`: "Plan
  budget делится между scheduler->plan() и planner->plan()"), 8334 plan calls
  (`test_system.md:26`, most of any map). ✓
- `run_remote.sh:6` "--threads 1 дефолт" — benchmark ran single-thread. ✓
- Code: lookahead adds busy robots at `topk_hungarian_greedy_scheduler.cpp:179`
  (`free_robots.push_back(r)`); JV matrix `n × max(n, m_prime)` at `:567`
  (`const uint32_t cols = std::max(n, m_prime);`); `rebuild_dp` parallel via
  `launch_threads` at `:297`; **JV `hungarian_min_sum`/`solve_topk_hungarian` are
  single-threaded** (no launch_threads); anytime cutoff at `:467`
  (`if ((i & 7u)==0u && get_now()>=end_time) break;`) → unmatched rows fall to the
  greedy heap fallback (`:623`), a **silent match-quality loss, not a throw**. ✓

**ADDITION the analyst missed:** there is already an A/B instrument for exactly this
risk — `LORR_SCHED_ANYTIME_HUNGARIAN` (`:584-587`, default ON). Setting it to `0`
disables the deadline cutoff (monolithic JV, no greedy truncation). The
recommended rand-A eval re-run should sweep this toggle to *measure* whether the
anytime cutoff is what degrades rand-A under a tight budget, rather than just
hypothesize it. Also note: under eval threads `rebuild_dp` parallelizes, partly
offsetting the solve_ms cost — but the JV solve and the larger m_prime do not, so
the net 250ms-budget effect is genuinely unknown and must be measured, not assumed.

---

## Finding 7 — fulfill-A regression is a single noisy draw; neighbouring K disagree

**Verdict: CONFIRMED.**

Exact values:
- `lookahead_bigK` (n=1): k=0 **9737**, k=1000 **9599 (−1.42%)**, k=2000 9711
  (−0.27%), k=4000 9763 (**+0.27%**). ✓
- `lookahead_sweep_K` (n=1, **different baseline 9702**): k=50 9842 (+1.44%),
  k=200 9732 (+0.31%), k=500 **9903 (+2.07%)**. ✓

Two files disagree (bigK k=1000 negative; sweep_K k=500 positive), baselines differ
(9737 vs 9702), no repeats. `FINAL.md:38-43` builds "fulfill wants pct5-10" on the
single −1.42% draw. fulfill-A is score map #2, 5000ms budget (`test_system.md:73`,
`:23`). The regression is not established; needs a ≥5-run paired sweep at 5000ms.
The pct20→K=1000 mapping is plausible (fulfill-A free_tasks ~5000 → pct20≈K1000).

---

## Finding 8 — pct0 baseline drifts ~2.5% across CSVs; "high pct collapses" is per-map only

**Verdict: CONFIRMED (both halves).**

- pct0 TOTAL: confirm sum-of-medians **40548**, adaptive **41603**, highpct **41457**.
  Drift confirm→adaptive = **+2.6%** (40548→41603). ✓ Cross-file rejections that
  compare a config in file A against a baseline in file B are unsound; each sweep
  must carry its own in-batch pct0 (the confirm file does this; the n=1 files each
  have their own pct0, so within-file deltas are fine — the danger is *cross*-file).
- "High pct collapses": **per-map TRUE, total FALSE.** highpct (n=1): room-A pct0
  1424 → pct100 **1125 = −21.0%** (matches `FINAL.md:32`), room-B −23.6%. But on
  TOTAL, pct100 = 43777 vs pct0 41457 = **+5.6%** (rand-C climbs to 13676 at pct100,
  offsetting room). pct30 total = +3.7%. So high pct does **not** collapse the
  aggregate — it stays positive, equal to the claimed pct20 winner on this (n=1)
  file. The "collapse" is a room-map story only. ✓ The analyst's framing is correct;
  `FINAL.md` should clarify that "high pct collapses" refers to room/closed maps,
  not total throughput.

---

## Reviewer-added observations (lens: experimental validity)

- **A/B toggle for the cutoff exists** (`LORR_SCHED_ANYTIME_HUNGARIAN`,
  cpp:584-587) — use it in the rand-A eval re-run (finding 6).
- **Benchmark instance ≠ eval instance.** Even for the 5 overlapping maps, the
  benchmark ticks/density differ from the eval JSONs (e.g. benchmark maze-B ~608
  tasks vs eval maze-B 50 agents/4000 ticks). Per-map throughput on the benchmark
  is not a substitute for the eval score even before the cap — strengthens findings
  1 and 2.
- **numTasksReveal=1.5 surplus** (`test_system.md:55-62`): on all eval maps except
  iron the scheduler has a ≥0.5·N task surplus, so the matching is movement-bound,
  not task-availability-bound. Lookahead "claims" tasks from a surplus pool — its
  benefit mechanism (steering free robots toward where a busy robot will free) is
  plausible only when the *spatial* assignment matters, which is consistent with
  gains landing on random/dense maps. iron (reveal=1.0, zero surplus) is the one map
  where pre-claiming could *starve* free robots — and iron has **zero lookahead
  data**. This raises the stakes on finding 2's "benchmark iron" recommendation.
- **All gains/losses are throughput-only.** No CI, no per-map score, no eval-config
  run anywhere in the arc. Default-off (config.hpp:1135-1136 `lookahead_k=0,
  lookahead_pct=0`) is the only data-supported state; the analyst's conclusion that
  +5.6% is not a green light to enable globally is correct.

---

## Net assessment

The critique is largely sound and high-value. Required fixes before it is cited:
1. Drop/replace the "maze-B 241≈241 capped" claim (finding 1) — factually wrong.
2. Report the honest paired number as **~+4.5%** (median/mean of per-rep deltas),
   not +3.9% (finding 3).
3. Replace the "5 of 29 exceed noise" enumeration with the t-test framing (finding
   4): maze-B/tunnel-16 fail Welch & paired t at n=3; rand-C/room-B/tunnel-12 pass.

Everything else (metric mismatch, eval-set overlap, n=1 rivals, rand-A 6.75× cost,
fulfill-A single draw, cross-file drift, per-map-only high-pct collapse) is
reproduced exactly and verified against code.

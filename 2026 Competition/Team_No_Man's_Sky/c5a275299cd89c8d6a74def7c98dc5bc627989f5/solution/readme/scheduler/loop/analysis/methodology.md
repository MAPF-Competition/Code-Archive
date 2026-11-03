# Lookahead scheduler — experimental-validity critique

Lens: experimental methodology. Goal: stress-test the conclusions in
`lookahead_FINAL.md` against the raw CSVs, the implementation, and the competition's
actual scoring rule. Every claim below is grounded in a file:line, a CSV number, or a
citation. Numbers recomputed from the CSVs in this directory.

**Bottom line:** the *direction* of the effect (single-task joint lookahead at a
moderate pct helps aggregate raw throughput on dense/random maps) is reproducible
across the 3 repeats and is probably real. But four of the headline claims are not
supported at the stated strength: (1) the "+5.6%" magnitude is inflated by the
aggregation method and by a metric that the competition does not use; (2) the two
biggest per-map "drivers" (maze-B +17.9%, tunnel-16 +28.4%) are inside their own
baseline noise; (3) the fulfill-A regression and the multi-task/offset/high-pct
rejections rest on single runs with no variance; (4) the whole study optimizes
*sum of raw finished tasks*, while the leaderboard scores *sum of per-map
throughput/best_global capped at 1.0* — and the eval map set barely overlaps the
benchmark set. None of this was measured under eval-like threading/budget.

---

## 0. What the competition actually scores (the metric the study optimized is wrong)

`submission.md:9`: `score_per_map = my_tasks / max(my_tasks, max_other_tasks_global)`,
and `Total.Score` is the **sum of per-map scores, each capped at 1.0**
(`submission.md:5`). This is the standard LoRR methodology — the ICAPS24 competition
paper and the GRAND replication paper both define it as throughput ÷ best-throughput,
in [0,1], summed across instances (see Sources). The benchmark study instead ranks
configs by **sum of raw `finished tasks`** (`lookahead_FINAL.md:19-26`).

These two objectives disagree sharply, for two structural reasons:

1. **The SUM-of-raw metric is dominated by a few big maps; the real metric weights
   every map equally (≤1.0 each).** From `lookahead_confirm_medians.csv`, the top-3
   scenarios by raw throughput are rand-C (27.0%), rand-D (20.6%), rand-A (19.7%) =
   **67.3% of the SUM metric**. A +13% on rand-C moves the *raw* total a lot but the
   *score* total by at most (1.0 − current_ratio) on that one map. Conversely a +28%
   on tunnel-16 (a tiny scenario, 0.8% of raw SUM) is worth the *same* ≤1.0 as rand-C
   under the real metric. The study's "drivers are rand-C/maze-B" reasoning is upside
   down for the actual objective.

2. **Cap at 1.0 kills most of the claimed gain.** On any map where our flagship is
   already at or near the global max (score ≈ 1.0), extra throughput is worth ~0
   score. `submission.md` shows maze-B max_global = 241 and our flagship ~241 (≈1.0),
   so the maze-B "+17.9%" buys essentially no score. The gain only converts to score
   on maps where we are *behind* the global max — which the benchmark cannot tell us.

The project's own honesty rule already says this: `AGENTS.md:377` — "Honest
comparison: total + min-ratio per map." The lookahead summary reports neither a
min-ratio nor a per-eval-map view; it reports a single raw-SUM number.

**Verdict:** "+5.6% total throughput" is not a leaderboard-score statement. It is a
raw-task statement on a benchmark set that is mostly off-leaderboard, under an
aggregation that over-weights the maps that matter least to the score.

---

## 1. Benchmark set vs eval set — the gain lands almost entirely off-leaderboard

The eval is 11 fixed maps (`test_system.md:21-31`): fulfill-A/B/C, room-A, room-B,
**rand-A**, maze-A, maze-B, iron, orz, bos.

The lookahead study swept: simple-1..8, tunnel-2..28, rand-A/B/C/D, maze-A/B,
room-A/B. **Overlap with the eval set = {rand-A, maze-A, maze-B, room-A, room-B}**,
5 maps. The decisive raw-SUM contributors (rand-B, rand-C, rand-D = 60% of the SUM
metric) and the entire simple-*/tunnel-* family **are not eval maps at all.**

On the 5 maps that both score and were swept (3-run medians, `confirm_medians`):

| eval map | pct20 vs pct0 | own baseline noise (max−min)/med | real signal? |
|---|--:|--:|---|
| rand-A | +5.1% | ±8.4% | inside noise |
| maze-A | +0.0% | ±4.1% | none |
| maze-B | +17.9% | ±18.9% | inside noise |
| room-A | −1.7% | ±5.4% | inside noise |
| room-B | +4.6% | ±1.7% | exceeds noise (small map, ≈0 score impact) |

So among scoring maps, **four of five are within their own baseline run-to-run
spread**, and the one clean win (room-B) is a 200-agent map already near score-cap.
The headline cross-map gain is carried by rand-B/C/D — which do not score.

---

## 2. Single-run vs median — most sweeps are n=1, and the one n=3 study shows why that's unsafe

Inventory of the CSVs (by `dummy_rep` presence):

| CSV | repeats | what it concludes |
|---|--:|---|
| `lookahead_confirm_medians.csv` | **3** | the winner pct=20 (+5.6%) |
| `lookahead_adaptive_pct_freetasks.csv` | 1 | pct sweep 0/2/5/10/20 |
| `lookahead_highpct_freetasks.csv` | 1 | "high pct collapses" |
| `queue_depth_x_pct.csv` | 1 | "queue_depth≥2 is −3..−8%" |
| `offset_weight_sweep.csv` | 1 | "offset_weight neutral/negative" |
| `lookahead_sweep_K_*`, `lookahead_bigK_*` | 1 | fulfill-A K behavior |
| `lookahead_crossmap_*` | 1 | abs-K rejection |

Only **one** of seven sweeps has repeats. And that one sweep directly contradicts the
single-run sweep on the same axis:

- Single-run `adaptive_pct`: pct20 total = **+8.5%**, pct10 = +0.7%.
- 3-run median `confirm`: pct20 total = **+5.6%**, pct15 = +2.0%.

The single run **overstated pct20 by ~2.9pp**. If the winning config's effect size
swings 5.6→8.5% between a 1-run and a 3-run estimate, every n=1 rejection
("queue_depth bad", "offset_weight bad", "high pct collapses") carries the same
unquantified swing and cannot be trusted at the precision claimed.

LMAPF benchmarking convention is 10–24 seeded instances with mean ± 95% CI (TFO
AAAI'24: 24 instances/config; MD-PIBT, CMU L2F thesis: 10 sims with 95% CI; APF: 15
instances). n=1 (and even n=3) is well below field norm, and no CI/variance is
reported anywhere in `lookahead_FINAL.md`.

---

## 3. Noise floor is much larger than assumed; the two top "drivers" are noise

`lookahead_FINAL.md` calls maze-B +17.9% and rand-C +13.1% "drivers." Recomputing the
baseline (pct0) run-to-run spread from the 3 repeats:

- **maze-B** baseline reps = [709, 608, 594] → CV 8.0%, (max−min)/med = **±18.9%**.
  pct20 median 717 is *below the best baseline run (709 ≈ 717)*. The "+17.9%" is
  measured against the median (608); against the max baseline it's ≈+1%. **Inside
  noise.**
- **tunnel-16** baseline = [305, 349, 451] → CV **16.6%**, spread ±41.8%. Its
  "+28.4%" is the largest single number in the table and is entirely inside its own
  baseline band. **Noise.**
- **rand-C** baseline = [10955, 11793, 10451] → CV 5.0%, spread ±12.3%. "+13.1%"
  barely clears its own spread — marginal, and n=3.

Sign-test over all 29 scenarios (pct20 median vs pct0 median): 18 win / 7 lose /
4 tie. But when each scenario's delta is checked against *its own* baseline spread,
only **5 of 29 show signal that exceeds noise** (rand-C, tunnel-20, tunnel-12,
simple-7, room-B; plus tunnel-26 as a real *loss* −15.5%). Everything else, including
maze-B and tunnel-16, is in-band.

Pooled per-scenario per-config CV across the whole confirm matrix = median 2.4%, mean
5.1% (84 configs). rand-C alone (CV 5.0%, 27% of SUM) injects ~±1.4% noise into the
TOTAL by itself. So a TOTAL delta of ~+2% (pct15) is at the edge of single-study
noise; +5.6% (pct20) is above it but the *magnitude* is soft (see §4).

To resolve a true 1% per-map effect at 95% CI you need n≈96 runs on a CV≈5% map and
n≈983 on tunnel-16 (CV≈16%). The per-map driver claims need either far more runs or
to be dropped.

---

## 4. Aggregation method inflates the headline by ~1.7pp

`lookahead_FINAL.md` aggregates as **sum of per-scenario medians** (Method A). That is
not the cleanest paired estimator — it lets each scenario contribute its own
best-behaved central value independently, which biases upward when variance is
asymmetric. Compare to **median of per-run summed totals** (Method B, the paired
estimate that respects that all 29 maps ran together within a seed):

| config | Method A (sum-of-medians) | Method B (median of run-totals) | paired per-rep deltas |
|---|--:|--:|--:|
| pct=15 | +2.01% | **+1.34%** | [−0.3, +2.2, +3.3]%, mean +1.76% |
| pct=20 | +5.62% | **+3.88%** | [+2.8, +4.6, +5.9]%, mean +4.46% |

Method A overstates the pct20 effect by **1.74pp** (5.62 vs 3.88). The honest paired
number is **~+3.9% on raw SUM**, not +5.6%. The good news for the proponent: the
paired per-rep deltas are all positive ([+2.8, +4.6, +5.9]%), so the *sign* is robust
across all 3 seeds — the effect direction survives; only the size is overstated.

(Note also: pct15 paired median is +1.34%, inside the ~±1.4% single-study noise from
rand-C alone → pct15 is not distinguishable from zero at n=3.)

---

## 5. The fulfill-A regression claim is a single-run artifact

`lookahead_FINAL.md:38-43` says fulfill-A pct20→K=1000 was "−1.4% (too big a K)" and
"fulfill wants pct5-10." Tracing the data:

- `lookahead_bigK_0_1000_2000_4000.csv` (n=1): k=0→9737, k=1000→9599 (**−1.42%**),
  k=2000→9711 (−0.27%), k=4000→9763 (**+0.27%**).
- `lookahead_sweep_K_0_50_200_500.csv` (n=1, *different baseline* 9702): k=50→+1.44%,
  k=200→+0.31%, k=500→**+2.07%**.

The "−1.4%" is one run at one K, and the neighbouring K values (2000, 4000) are flat
to positive in the *same* file, while a different file shows K=500 = +2.07%. With
fulfill-A's own baseline noise unknown (no repeats here) and the two files
disagreeing, **the fulfill-A regression is not established** — it is one draw from a
noisy distribution. Given fulfill-A is the #2 score map (`test_system.md:73`,
budget 5000ms), this needs a 5-run paired check before any pct is shipped.

---

## 6. threads=1 hides the cost side; the gain map is the most budget-starved eval map

The benchmark ran threads=1 (`run_remote.sh:6` default). Lookahead enlarges the
matching: it adds top-K busy robots to `free_robots`
(`topk_hungarian_greedy_scheduler.cpp:179`), which grows both the top-K union M'
(more columns) and the JV-Hungarian cost matrix `n × max(n, m')`
(`topk_hungarian_greedy_scheduler.cpp:567-575`). Measured cost, pct0 vs pct20
(median `scheduler.dispatch.solve_ms_avg`, `confirm_medians`):

| eval map | budget (ms) | sched ms pct0 | sched ms pct20 | slowdown |
|---|--:|--:|--:|--:|
| **rand-A** | **250** | 2.47 | **16.69** | **6.75×** |
| maze-B | 500 | 0.15 | 0.24 | 1.60× |
| room-A | 600 | 0.31 | 0.54 | 1.75× |
| room-B | 3000 | 0.41 | 0.71 | 1.75× |

On **rand-A** — the single scoring map that showed a (noisy) gain — pct20 makes the
scheduler **6.75× slower** (2.47→16.69ms). rand-A's plan budget is only 250ms,
**shared between scheduler->plan() and planner->plan()** (`test_system.md:12`), with
**8334 plan calls** (`test_system.md:26`, the most of any map). At threads=1 with
unconstrained scheduler time the benchmark never paid for this; on eval the 16.69ms
scheduler slice is taken straight out of the EPIBTX planner's share of 250ms. Whether
the +5.1% rand-A throughput survives once the planner loses ~14ms/call per cycle was
**not measured**. The headline experiment systematically omitted the cost half of the
tradeoff on exactly the map where the benefit was claimed.

(`rebuild_dp` is multi-threaded — `topk_hungarian_greedy_scheduler.cpp:297` — so under
eval threads the dp-build parallelizes, but the single-threaded JV-Hungarian
`solve_topk_hungarian` and the larger m' do not, and the anytime cutoff at
`:467` will start truncating the matching under a tight deadline, degrading match
quality rather than throwing — a silent quality loss the throughput-only benchmark
can't see at threads=1.)

---

## 7. "one flagship for all maps" — is a single global pct defensible?

Project rule (MEMORY: `feedback_no_hybrid_planner`): submission is one flagship for
all maps; no per-map dispatch. So the question is whether a *single* `lookahead_pct`
helps the *score sum* across all 11 eval maps. The evidence says: unknown, and
plausibly negative on the highest-value maps.

- fulfill-A (score map #2, 5000ms): the data hint at a regression at the pct that wins
  cross-map (§5), unverified.
- rand-A (score map): +5.1% throughput but +6.75× scheduler time under a 250ms budget
  (§6) — net score effect unmeasured.
- iron, orz, bos, fulfill-B/C (large share of the 11-map score sum, including the
  single biggest map iron, `test_system.md:72`): **never benchmarked with lookahead at
  all.** Lookahead on iron/orz (huge N, Lazy/ALT HM, tight budget) is a complete
  blank. Shipping a global default-on pct would flip behavior on these maps with zero
  data.

A defensible "one flagship" decision requires the lookahead config measured on all 11
eval maps under eval threads/budget, scored with the real per-map-capped formula.
Until then, default-off (current state, `config.hpp:618`) is the only supported
position; the +5.6% is not a green light to enable globally.

---

## Conclusions that need more evidence, and the experiment to settle each

1. **"+5.6% total" is overstated; honest paired estimate is ~+3.9% on raw SUM, and
   the leaderboard metric is different entirely.**
   Settle: re-aggregate the existing 3 runs as median-of-run-totals (paired) — done
   here, gives +3.88%. Then re-score with `score = Σ min(1, my/best)` using
   `recompute_submission_scores.py` inputs, not raw SUM.

2. **maze-B +17.9% and tunnel-16 +28.4% are inside their own baseline noise.**
   Settle: 10-run paired (pct0 vs pct20) on maze-B and tunnel-16; report mean ± 95% CI.
   Expect maze-B effect to shrink toward ~+2% and lose significance.

3. **fulfill-A regression (and pct5-10 recommendation) is a single draw.**
   Settle: 5-run paired sweep pct ∈ {0,5,10,15,20} on fulfill-A at its real 5000ms
   budget; only call a regression if the CI excludes 0.

4. **The rand-A gain is unverified under eval threading/budget — the one place cost
   was ignored.** Settle: run rand-A pct0 vs pct20 with the eval thread count and the
   250ms budget (the real `--threads`/`--parallel` of the submission), 5-run paired,
   and watch both throughput AND `scheduler.dispatch.solve_ms_avg` /
   `planner.*.solve_ms_avg`. Confirm the scheduler isn't starving the planner.

5. **iron/orz/bos/fulfill-B/C with lookahead = zero data.** Settle: one paired run of
   the full 11-map eval set (pct0 vs chosen pct) under eval config, scored with the
   capped per-map formula, before any default-on.

6. **The pct/queue_depth/offset_weight rejections are n=1.** Settle: at minimum 3-run
   medians on the runner-up configs (pct10, pct30, queue_depth=2) so the rejection
   thresholds carry the same n as the winner. Currently the winner has n=3 and its
   rejected rivals have n=1 — an unfair comparison.

---

## Sources (literature lens)

- LoRR competition scoring (per-instance throughput ÷ best, in [0,1], summed):
  ICAPS24 "The League of Robot Runners: Competition Goals, Designs, and
  Implementation" — https://harabor.net/data/papers/lorr-demo-icaps24.pdf ;
  GRAND (replicates the competition scoring) — https://www.arxiv.org/pdf/2512.03194 ;
  project doc `solution/readme/problem/submission.md:9` and `test_system.md:21-31`.
- LMAPF variance/seed convention (10-24 seeds, mean ± 95% CI):
  TFO AAAI'24 — https://arxiv.org/html/2308.11234v4 ;
  MD-PIBT — https://arxiv.org/pdf/2603.23405 ;
  CMU L2F thesis — https://www.ri.cmu.edu/app/uploads/2025/08/Master_Thesis.pdf .
- Benchmark significance under-reporting (general ML eval):
  "Quantifying Variance in Evaluation Benchmarks" — https://arxiv.org/html/2406.10229v1 .

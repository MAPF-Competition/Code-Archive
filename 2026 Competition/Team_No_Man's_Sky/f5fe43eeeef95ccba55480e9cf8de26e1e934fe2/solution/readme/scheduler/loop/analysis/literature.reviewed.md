# Literature lens — REVIEWED

Reviewer pass over `literature.md`. Every finding was checked against the actual
code (`topk_hungarian_greedy_scheduler.cpp`, `scheduler_dispatch.cpp`,
`config.{hpp,cpp}`, `src/motion_metrics.cpp`, `scripts/benchmark.py`) and the raw
CSVs in `solution/readme/scheduler/loop/`. Paper claims (arXiv content) were NOT
re-fetched — web access in this pass was not used; citation *identities* are
trusted as the analyst stated them, but every code:line and every CSV number was
independently recomputed. Where the analyst's number came from a different
column/aggregation than claimed, it is corrected below.

---

## CROSS-CUTTING CORRECTION 0 — the metric the whole arc is scored on

This underlies several findings and the analyst never spells it out, so it goes
first.

There are **two different "finished" columns** in every CSV and they disagree by
2-3× on warehouse maps:

- `finished tasks` (CSV col 14) = `data["numTaskFinished"]`, the LoRR framework's
  own delivered-task counter (`scripts/benchmark.py:1932`). **This is the
  competition / submission objective** ("total throughput" in the brief).
- `throughput.finished` (CSV col 73) = `metrics["throughput"]["finished"]` =
  `finish_ticks.size()` from a *movement-log reconstruction*
  (`src/motion_metrics.cpp:461-505`); it only counts tasks it can confirm reached
  their final waypoint from the action trace, and is only emitted when the
  expensive motion analysis runs. The benchmark.py comment "= numTaskFinished"
  (`scripts/benchmark.py:295`) is **STALE/wrong**: on fulfill-A `finished
  tasks`=9737 but `throughput.finished`=3673 for the *same* run.

Why it matters: on fulfill-A K=1000, `finished tasks` says **-1.4%** (9599 vs 9737)
while `throughput.finished` says **+4.1%** (3825 vs 3673) — opposite signs. The
analyst's headline numbers all use `finished tasks`, which is the **correct**
metric, so the conclusions stand — but any future re-analysis must not silently
switch to `throughput.finished`, and the "room collapse -21%" figure is
metric-specific (see finding on high-pct). FINAL.md's table (simple=832,
tunel=4176) was confirmed to be the `finished tasks` column of
`lookahead_confirm_medians.csv`, so the project's own headline already uses the
right metric. Recommend fixing the stale benchmark.py:295 comment.

A second data-hygiene note: `lookahead_adaptive_pct_freetasks.csv` and
`lookahead_highpct_freetasks.csv` are **single-run** (one row per
label×scenario). The analyst described adaptive_pct as "median-of-repeats" — that
is wrong; the median-of-3 lives only in `lookahead_confirm_medians.csv` (3 reps
encoded as `dummy_rep=1/2/3`). The +5.6% headline DOES reproduce from the proper
median-of-3 (I get +5.3% finished / +7.3% throughput.finished at pct=20), so the
conclusion is fine, but cite the right CSV for "median".

---

## Finding 1 — Horizon-gated selection (remaining≤H) instead of count/pct
**Verdict: corrected. Importance 4.**

Code citations all check out:
- count/pct selection: `build_lookahead_pool` eff_k logic at
  `topk_hungarian_greedy_scheduler.cpp:122-128` (analyst said 122-160 — the
  selection-by-count is 122-128; 130-160 is the remaining/sort machinery).
- `remaining` is computed at :147-152 and `by_remaining` is `partial_sort`ed at
  :160 — confirmed, so a `remaining ≤ H` gate is genuinely cheap to add (the
  quantity already exists; it's a `< H` filter on the loop at :165).
- bigK fulfill-A: `finished tasks` 9599 (K=1000) vs 9737 (K=0) = **-1.42%** —
  confirmed (`lookahead_bigK_0_1000_2000_4000.csv` rows 0,1).

Corrections to the evidence string:
- "sched 39->217ms": that is `scheduler.dispatch.solve_ms_avg` (39.57→217.54),
  NOT `avg scheduler time (ms)` (which is 44.05→221.14). Both columns exist and
  both show the ~5× blow-up, so the *point* is right; the column label was
  imprecise.
- The -1.4% is on `finished tasks` (the right metric — see Correction 0). On
  `throughput.finished` the same run is +4.1%. The recommendation's framing "fixes
  the throughput+latency blowup" should read "fixes the *finished-task* regression
  + the scheduler-time blowup" — throughput.finished does not regress there.

The idea itself (horizon gate) is sound and well-motivated: a fixed K is
map-blind, and the data shows large K hurts on the one map (fulfill) where free
robots are many and busy robots free up slowly. Horizon-gating self-scales. The
arXiv:2310.02353 rule `t_R < τ+H` is the textbook analogue (citation trusted, not
re-fetched). Keep default-off. Solid #1 candidate for next iteration.

## Finding 2 — Cost metric is first-order; matching optimality second-order
**Verdict: corrected. Importance 3.**

The literature framing (LRR-WINNER beats optimal G-OPT via heuristic ranking;
Flow-TA greedy ~4.5-15% behind optimal) is trusted. Code lever is real:
`source_weight` enters `get_dist` at :106-107 — confirmed.

**Factual error:** the analyst says `source_weight` default is **3** ("config.hpp:607").
config.hpp:607 is a *comment* ("default 3, как у HUNGARIAN winning"). The actual
compiled default in `kDefaults` is **`source_weight = 5`** (config.hpp:1132). The
comment at :607 is STALE and contradicts the code — classic "comment lies". So the
analyst quoted the wrong default. (Also: the env var is
`LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT`, not `..._GREEDY_SOURCE_WEIGHT`,
config.cpp:349.)

The "map-dependent source_weight" evidence (config.hpp:509-516) is from the
**GreedyConfig** (the GREEDY scheduler's source_weight w=1..5 per-map table), not
the topk scheduler's — a related-but-different knob. The qualitative claim ("right
w is map-dependent") is supported, but the exact line is for a sibling scheduler.

Recommendation (invest in per-pair cost, consider map-gated source_weight + idle/
service terms) is reasonable and cheap. Importance held at 3 — it's strategic
guidance, not a concrete tested win.

## Finding 3 — Base scheduler = standard G-OPT; top-K + greedy-fallback are the scaling tricks
**Verdict: confirmed. Importance 2.**

All code citations verified:
- `get_dist` :93-110 (HM-pair scalar cost) — confirmed.
- JV-Hungarian `hungarian_min_sum` spans :448-517 — confirmed (analyst said
  448-517; exact).
- greedy fallback: top-K post-Hungarian fallback :621-638 and `solve_greedy_heap`
  :642-679 — confirmed.
- `solve` branch on `n < threshold` (Hungarian) else greedy heap at :699-706 —
  confirmed.

This is the lowest-risk finding: it just says "don't rewrite the core; the
greedy-above-threshold fallback is the correct scalability choice." True and
useful as a guardrail. Importance 2 (it prescribes *no* action).

## Finding 4 — ITO (AAAI-20) backs earlier-availability bias (= offset_weight); map-gate it
**Verdict: confirmed (and strengthened by data the analyst did not fully exploit). Importance 3.**

Code: `lookahead_offset_weight` enters `get_dist` at :106 (the `base_offset *
lookahead_offset_weight` term) — confirmed. config.hpp:642 is the comment for the
field; the field itself is config.hpp:643, default 1 (config.hpp:1139) — minor.

Data check (`offset_weight_sweep.csv`, per-map, `finished tasks`; this sweep is at
fixed lookahead-on):
- MAZE: ow=1 →1126, ow=2 →**1233 (+9.5%)**, ow=8 →1242 (+10.3%)
- ROOM: ow=1 →2166, ow=8 →**2197 (+1.4%)**
- RANDOM: ow=1 →36043, ow=8 →34586 (**-4.0%**)
- TOTAL: ow=1 →44456 → ow=8 →43070 (**-3.1%**)

This is an almost-perfect confirmation of the ITO hypothesis: a stronger
availability bias *recovers maze and room but penalizes random*, which is exactly
why a **map-gated** offset weight (heavy on maze/room, =1 on random, via the
project's `*_RANDOM_ONLY` gate inverted to "not random") is the right experiment
and a global offset_weight is not. The baseline regression numbers the analyst
quoted (MAZE 1136→1017, ROOM 2299→2178 at pct=20) are correctly taken from
`lookahead_adaptive_pct_freetasks.csv` (single-run, finished metric). I would
raise this to a top-2 next experiment alongside finding 1.

## Finding 5 — Lookahead is novel (claim-only steering); keep write-back disabled
**Verdict: corrected. Importance 2.**

Mechanism is verified: `solve` restores the lookahead robot's current task at
:727-732 (`desires[r] = robots[r].task_id`), and lookahead robots are excluded
from arbitrary fallback at :713-715 — so the claim genuinely is not written to the
framework. Good.

**Imprecision to correct:** the analyst frames it as "we never reassign working
robots, unlike Foresee — this avoids the validate race." But the dispatch layer
DOES reassign working robots' *tasks*: `SCHEDULER_ENABLE_REASSIGN` defaults **ON**
(CMakeLists.txt:312 → 314), and `build_straple_task_pool` puts a task back into the
free pool (is_taken=false) when its owner is still en-route but farther than
Manhattan≤2 (scheduler_dispatch.cpp:127-151). So mid-flight task reassignment
already happens for the *free*-pool matcher; what the lookahead restore prevents is
writing the *busy lookahead claimer's* newly-won task. The Manhattan≤2 guard
(:142-147) is the actual race mitigation, and it is about reassigning *away from*
an en-route owner — not about the lookahead claimer. The recommendation ("don't
adopt Foresee write-back") is still correct, but the stated reason ("dispatch
avoids reassigning working robots") is wrong: it avoids reassigning *near*
(Manhattan≤2) owners, while freely reassigning far ones. Note also the sibling
analysis files disagree (`data.md:56` says reassign is "off"; `integration.md:113`
says "ON") — the code is truth: **ON by default**. Importance 2 (it's a
do-not-do).

## Finding 6 — queue_depth≥2 = capacitated-MAPD; net-negative for single-task agents
**Verdict: confirmed. Importance 2.**

Code: `preclaim_queue_chains` :187-219 reserves a chain by stamping
`task_to_robot[best_t] = r` (:213) so the free matcher/fallback skip those tasks —
confirmed it only *removes tasks from the pool*, the busy agent never actually
serves the chain (its schedule is restored at :727-732). So it is pre-claim
reservation, not capacitated service — exactly the analyst's point.

Data (`queue_depth_x_pct.csv`, `throughput.finished` TOTAL — per-map split
unreliable here because the label has embedded commas that shift columns, but the
metric column was read at the correct shifted index):
- pct=20: depth1=1254, depth2=1190 (**-5.1%**), depth3=1120 (**-10.7%**)
- pct=10: depth1=1222, depth2=1241 (+1.6%), depth3=1165 (-4.7%)

Net-negative for depth≥2 confirmed, consistent with the "-3..-8%" claim
(directionally; the deepest case is worse, -10.7%). Recommendation (don't revive;
would need true capacitated semantics) is correct. Importance 2.

## Finding 7 — Pairwise congestion cost is a dead end; congestion belongs in flow edges
**Verdict: confirmed. Importance 2.**

Code: `get_dist` produces a single HM scalar per (robot,task) with no per-cell load
term (:93-110) — confirmed, there is structurally nowhere to attach vertex/edge
congestion in the pairwise model. FINAL.md line 36 ("congestion-share не двигался,
эффект = шум") confirmed verbatim. The Flow-TA `FCost(e)=1+p_v+c_e` framing is
trusted (not re-fetched). Note: a `CongestionGreedyScheduler` with a zone-load
penalty already exists in the codebase (config.hpp:547-562,
`LORR_CONGESTION_GREEDY_WEIGHT`) — i.e. the project already *tried* congestion-aware
greedy outside the topk path; that reinforces "don't re-attempt it in get_dist."
Recommendation sound. Importance 2.

---

## Findings the analyst MISSED in this lens

**M1 (data-hygiene, importance 3): the `finished tasks` vs `throughput.finished`
metric split flips fulfill-A and softens "room collapse".** Documented in
Correction 0. The brief's KEY RESULT "high pct (30-100%) collapses room (-21%)" is
true ONLY on `finished tasks` (ROOM 2139→1671 at pct=100 = -21.9%,
`lookahead_highpct_freetasks.csv`). On `throughput.finished` ROOM only drops -9.6%
and at pct=30-50 ROOM *improves*, and the **TOTAL `finished tasks` is +5.6% even at
pct=100** (43777 vs 41457) — the collapse is a per-group, single-metric statement,
not a global one. This does not overturn the pct≈15-20 choice (smaller K is still
better cross-map and avoids the room hit), but the framing "high pct collapses" is
narrower than stated. Worth a one-line caveat in FINAL.md.

**M2 (literature gap, importance 2): WPPL / "Scaling Lifelong MAPF to More
Realistic Settings" (SoCS-24, arXiv:2404.16162) is cited in the Sources list but
never mapped.** That team's public code (DiligentPanda/MAPF-LRR2023) is the LoRR
reference solution and its task-assignment is also free-agents-only greedy/
flow — another independent confirmation that lookahead (busy-agent claiming) is
novel relative to the field, and a concrete codebase to diff the assignment loop
against. Low effort to add as a comparison point; strengthens the novelty claim in
finding 5.

**M3 (methodology, importance 2): the offset_weight sweep already gives the
map-gating answer — finding 4's experiment is half-done.** The per-map numbers in
finding 4 above show the maze/room-vs-random tradeoff cleanly. The missing step is
trivial: gate offset_weight by "not RANDOM" (the project's `*_RANDOM_ONLY` pattern,
inverted) and re-run. This is a more concrete, lower-risk next move than the
analyst's text implies, because the ablation data already isolates the sign per map
family.

**M4 (correctness, low importance 1): stale comments to fix.** Two code comments
contradict the code and could mislead future agents: config.hpp:607
("default 3" — actual 5) and benchmark.py:295 ("throughput.finished =
numTaskFinished" — they differ 2-3×). Both are cheap one-line fixes and both
already caused imprecision in this analysis.

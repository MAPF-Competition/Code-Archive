# S-track: format, reproduction, and full scheduler-experiment history

Research date 2026-06-11. Sources = code (truth) + docs (flagged "doc-claimed" when not
backed by a CSV I could see). All paths absolute-from-repo-root unless noted.

Last S-track submission: **#35 = 5.295 (Total tasks 63197)**; our best-ever S-track = **#14
= 5.310**; competitor public S-track posting = **6.345** (the 5.295/5.310/6.345 numbers are
from the task brief; cross-checked against `submission.md` which records #35=5.295 and the
older competitor 7.628 / 9.507 numbers under earlier max_global epochs — see "score is
retroactive" below).

---

## PART A — What the S-track IS (verified against code)

### A.1 The three components and who owns them

Per-tick loop has three replaceable pieces (start-kit entry files at REPO ROOT, not under
`solution/`):
- **Scheduler** — `src/TaskScheduler.cpp::plan()` (line 51). Assigns task ids to robots.
- **Planner** — `src/MAPFPlanner.cpp::plan()` (line 49). Produces collision-free multi-step actions.
- **Executor** — `src/Executor.cpp` (TPG-based GO/STOP for the fast tick loop).

`Prepare_Your_Submission.md:326`: **"Scheduling Track: implement your scheduler; default
planner + default executor run with it."** So on S-track the *only* thing that varies between
participants is the scheduler; planner+executor are the stock starter-kit code, identical for
everyone. (For comparison `Prepare_Your_Submission.md` E-track = only executor varies, planner+scheduler default.)

### A.2 How DEFAULT planner / DEFAULT scheduler get forced — the dispatch

We do NOT have server source; the forcing is reproduced *locally* by selecting the DEFAULT
config, and on the real server by the harness building the stock entry. The dispatch that
chooses stock-vs-ours lives in the bridge:

- `src/MAPFPlanner.cpp:63` → `if (straple::use_straple_planner(env))` else
  `DefaultPlanner::plan(...)` (`src/MAPFPlanner.cpp:67`).
- `src/TaskScheduler.cpp:72` → `if (straple::use_straple_scheduler(env))` else
  `DefaultPlanner::schedule_plan(...)` (`src/TaskScheduler.cpp:75`).

The probes (`solution/src/bridge/shared_env_bridge.cpp`):
- `use_straple_planner(env)` (line 595): **returns `false` (→ stock DefaultPlanner) iff
  `get_config().planner.type == PlannerType::DEFAULT`** (line 596-598). Otherwise checks
  per-test enable.
- `use_straple_scheduler(env)` (line 609): **returns `false` (→ stock DefaultPlanner
  scheduler) iff `get_config().scheduler.type == SchedulerType::DEFAULT`** (line 610-612).

So **to reproduce S-track you set planner=DEFAULT, executor=DEFAULT, guidance=DISABLE and keep
your custom scheduler**: planner falls through to stock TFOG-PIBT, executor to stock TPG, and
only our scheduler runs. Config is read from `LORR_PLANNER` / `LORR_SCHEDULER` / `LORR_GUIDANCE`
/ `LORR_EXECUTOR` env vars (header doc `shared_env_bridge.hpp:11-18`; defaults in
`solution/src/utils/config.hpp` kDefaults; env override parsed in `solution/src/utils/config.cpp`).

**What we CAN control on S-track:** the scheduler only (its algorithm + all `LORR_SCHEDULER_*` /
`LORR_TOPK_HUNGARIAN_*` knobs, the scheduler mode BACKGROUND/DEFAULT, reassign, cap, guard).
**What is FIXED:** the planner (stock anytime TFOG-Guided-PIBT) and the executor (stock TPG).
The scheduler also controls *timing leverage* — `Prepare_Your_Submission.md:286,294-295`: the
default scheduler is given `time_limit/2`; **the sooner `schedule_plan()` returns, the more time
the (anytime) default planner gets** → returning fast directly raises planner solution quality.
This is exactly the lever the BACKGROUND scheduler mode exploits (see A.6).

### A.3 What the DEFAULT planner is (high level)

`default_planner/planner.cpp:1-15` header + `Prepare_Your_Submission.md:282-285`: a variant of
**Traffic-Flow-Optimised Guided PIBT** (Chen et al., AAAI-2024). Each episode it (1) runs a
bounded Frank-Wolfe traffic-flow phase to update guide paths, then (2) runs PIBT (Okumura et al.)
to produce a multi-step plan. **Anytime**: with little time it degrades to vanilla PIBT; with
more time it recomputes guide paths to improve arrival. Confidence: high — read the source header
and `Prepare_Your_Submission.md`.

### A.4 The DEFAULT scheduler (the baseline we must beat)

`default_planner/scheduler.cpp` (full file, 101 lines). Algorithm:
- Persistent `free_agents` / `free_tasks` sets across ticks (`scheduler.cpp:14-15,33-34`).
- For each free agent (iteration order = `unordered_set::begin()` = hash-pseudo-random,
  `scheduler.cpp:40`): pick the free task with **minimum makespan** = sum of `get_h` over the
  task's errand locations in order (`scheduler.cpp:69-72`). Assign it; **never reassigned**
  (`scheduler.cpp:83-87`).
- Single-threaded, time-bounded to the passed `time_limit` (which is `time_limit/2` of the tick),
  O(|free_agents|·|free_tasks|·avg_errands).
- **Key weaknesses** (this is what our schedulers attack): agent-first greedy (first agent in hash
  order grabs best task), no global matching, no reassignment, no source-distance weighting.

### A.5 Per-map score → tasks

`solution/readme/problem/submission.md:9` (doc, but consistent with the recompute script logic at
:13-15): **`score_per_map = my_tasks / max(my_tasks, max_other_tasks_global)`**, capped at 1.0
(you only reach 1.0 if you are the leaderboard max on that map). **Total = sum of the 11 per-map
scores** (so max Total = 11.0). The "tasks" counter is `numTaskFinished` from the framework
(`scripts/benchmark.py:1952` reads `data["numTaskFinished"]`; that is the competition objective —
NOT `throughput.finished`, which is a movement-log reconstruction that differs 2-3× on warehouse,
see `analysis/literature.reviewed.md:14-49`).

**Retroactive scores (critical for interpreting history):** scores in `submission.md` change over
time because `max_global` rises whenever any competitor improves. E.g. the same competitor reads
as 7.628 (2026-05-06 epoch), 9.507 (2026-05-10 epoch, new stronger entrant). The brief's 6.345
competitor vs our 5.295/5.310 is the current S-track epoch. **Implication for scheduler work
(`analysis/FINDINGS_RANKED.md:32`, importance 5):** a raw-task SUM gain can be worthless if it lands
on maps already at score 1.0 (orz, room-A/B at various epochs) or on non-eval maps. Optimize
**capped per-map score on the real 11 eval maps**, not raw task sum on the rand-heavy bench set.

### A.6 How the BACKGROUND scheduler mode wins on S-track (mechanism)

The biggest recent S-track lever. `LORR_SCHEDULER_MODE=BACKGROUND` runs the scheduler on a
snapshot in a separate thread (`AsyncScheduler` in `scheduler_dispatch.cpp`), so `schedule_plan`
returns near-instantly each tick. Two effects, both verified by data in
`background_iter_results.md`:
1. **Critical-path offload** — the main thread only *applies* a ready schedule; the scheduler no
   longer shares the tick budget with the planner → the anytime DEFAULT planner gets the full
   remaining time → better paths → higher throughput. Proven clean: BG (stable, reassign-off) =
   **+2.1% vs DEFAULT with ZERO schedule errors** (`background_iter_results.md:63-84`, bench 3).
2. **Reassignment enabler** — synchronous reassign collapses (budget-bloat: nearly the whole fleet
   becomes "free" each tick → `rebuild_dp` hits the budget → Hungarian times out → garbage
   fallback, −63% on rand-A, `HANDOFF.md:50-62`). BG removes the hard TL so reassign becomes viable.

---

## PART B — How to reproduce S-track locally (run_remote.sh)

**Builds/benches ONLY via `./scripts/run_remote.sh`** (rsync→build→run→pull on REMOTE_HOST
из `.remote_host`). Never build locally (project rule).

Flag names (from `scripts/run_remote.sh` header + `scripts/benchmark.py`):
- `--planners DEFAULT` → `LORR_PLANNER=DEFAULT` (benchmark.py:1740) → stock TFOG-PIBT.
- `--schedulers <NAME>` → `LORR_SCHEDULER=<NAME>` (benchmark.py:1742) → our scheduler under test.
- `--executors DEFAULT` → `LORR_EXECUTOR=DEFAULT` (benchmark.py:1746) → stock TPG.
- `--guidances DISABLE` → `LORR_GUIDANCE=DISABLE` (benchmark.py:1744).
- `--steps N` (default 10000), `--threads N` (default 1), `--parallel M`.
- Scheduler-specific env via `--env-sweep KEY=v1,v2` (e.g.
  `LORR_SCHEDULER_MODE=DEFAULT,BACKGROUND`, `LORR_SCHEDULER_REASSIGN=0/1`,
  `LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT=...`, `LORR_SCHEDULER_REASSIGN_CAP=...`,
  `LORR_SCHEDULER_BG_REASSIGN_GUARD=...`).

**Map-type groups** (`run_remote.sh:7-8` header; lists in `benchmark.py:775-789`):
- `simple` = `simple-1..simple-8` (8 synthetic).
- `tunel` (alias `tunnel`) = `TUNNEL_MAP_SCENARIOS` (tunnel-*).
- `dense` = **`maze-A maze-B room-A room-B rand-A rand-C rand-B rand-D`** (8 maps; this is the
  primary scheduler bench set — but see the gap below).
- Real eval maps live in `SCENARIOS` (benchmark.py:497+): `fulfill-A/B/C`, `bos`, `iron`, `orz`,
  `maze-A/B`, `room-A/B`, `rand-A`. **NB: `--threads 8` for fulfill/iron (10k agents), else they
  barely simulate.**

Canonical S-track reproduction command (the one in `improve.md:103-113`, 8 schedulers across the
8 dense maps):
```bash
./scripts/run_remote.sh \
  --scenarios rand-A rand-B rand-C rand-D maze-A maze-B room-A room-B \
  --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY ... \
  --guidances DISABLE --executors DEFAULT --steps 10000 --parallel 32
```
**Coverage gap (`FINDINGS_RANKED.md:33`, importance 5):** the `dense` bench overlaps the eval set
only 5/11 (rand-A, maze-A/B, room-A/B). iron / orz / bos / fulfill-A/B/C have ZERO scheduler-bench
data, and 4 of the 5 overlapping maps are inside run-to-run noise. iron (numTasksReveal=1.0, no
task surplus) is the single biggest score source AND untested → highest risk. **Any default-on
decision must be re-validated on the real eval maps with the capped score.**

---

## PART C — Current default config (config.hpp kDefaults — TRUTH, supersedes stale HANDOFF "default-off")

⚠ **The flagship default has CHANGED since HANDOFF.md was written.** `HANDOFF.md` / `lookahead_FINAL.md`
repeatedly say "all flags default-off, flagship byte-identical." That is **stale**. Actual
`solution/src/utils/config.hpp` kDefaults (lines 1308-1428):
- `scheduler.type = TOPK_HUNGARIAN_GREEDY` (line 1308); `sw=5, k=100, threshold=2000` (1341-1343).
- **`scheduler.mode = BACKGROUND`** (line 1314) — promoted to default.
- **`enable_reassign = true`** (line 1424) — promoted to default.
- **`bg_reassign_guard = 6`** (line 1425), **`reassign_cap = 3000`** (line 1428).
- lookahead OFF: `lookahead_k=0, lookahead_pct=0, lookahead_base=0, queue_depth=1,
  offset_weight=1, stability_bonus=0` (lines 1344-1378).
- `source_weight` default really is **5** for topk (config.hpp:1341). The `// default 3` comment at
  config.hpp:751 is STALE (it's the LNS field comment) — flagged in `literature.reviewed.md:89-92`.

So the BG+reassign+guard6+cap3000 config IS the current flagship scheduler default. **But on the
DEFAULT planner (S-track) it does NOT beat plain TOPK_HUN** (#35 BG+reassign=5.295 < #14
plain=5.310) — see Part E. The +18%/+28%/+63% wins were measured with the EPIBTX flagship planner,
not the DEFAULT planner; the breakthrough was *synergy EPIBTX+BG+reassign*, per
`submission.md:35` note.

---

## PART D — Scheduler ideas TRIED (with results + provenance)

Roster: `DEFAULT, GREEDY, MULTI_GREEDY, CONGESTION_GREEDY, HUNGARIAN_GREEDY,
TOPK_HUNGARIAN_GREEDY, SSP_GREEDY, LNS, LNS2` (`schedulers.md:15-17`). Universal cost:
`dist(r,t) = sw·hm(r.node→t.targets[0]) + Σ_{i>0} hm(t.targets[i-1]→t.targets[i])`.

Legend: WIN / NEUTRAL / FAIL. "doc-claimed" = stated in a doc but I did NOT see the backing CSV
this pass; "CSV-backed" = a CSV exists in `loop/` (the FINDINGS_RANKED re-verification confirms the
n=3 file reproduces).

| Idea / scheduler | Result | Numbers | Source | Verdict & WHY |
|---|---|---|---|---|
| **GREEDY** edge-first heap + sw + reassign | submitted #5, NEUTRAL vs DEFAULT total | total 7.581 vs 7.566 (+0.015), huge per-map spread −0.339 orz … +0.225 maze-A; S-track 6.148 | `greedy_vs_default_scheduler.md:27`; `improve.md:88` | Better *matching*, but DEFAULT's hash-randomness = de-facto congestion control. Greedy wins open/sparse (maze/bos/rand), loses narrow/dense (orz/fulfill). doc-claimed table. |
| **HUNGARIAN_GREEDY** dense JV (N<300) else heap | submitted #13, small WIN | +1.87% to GREEDY total; S-track 6.731; maze-A/B +60% | `improve.md:65-69,174`; `schedulers.md:83-89` | Exact min-sum helps small-N (maze/room). N≥300 → identical to GREEDY fallback, so no help on big maps. doc-claimed. |
| **TOPK_HUNGARIAN_GREEDY** sparse top-K JV (N<2000) else heap. sw=5,k=100,thr=2000 | submitted #14 ★ flagship; WIN | +9.13% to HUN total; +11.2% to GREEDY on 8-scn sweep; S-track total 6.834 / score 5.310 | `improve.md:50-56`; `schedulers.md:91-98`; kDefaults config.hpp:1341 | Current flagship scheduler. On N≥2000 (iron/fulfill) → heap fallback, so its gain there is only from sw, not Hungarian. Regressions vs #13: room-A −81, orz −299. doc-claimed sweep; n=3 confirm exists only for lookahead. |
| **source_weight sweep** (linear, global) | FAIL as a global knob | per-map best differs: w=5 bos/rand-A; w=2 orz/room/fulfill-C/maze; w=1 fulfill-A/B | `improve.md:90-95` | sw changes *regime*, doesn't interpolate. High sw on long-HM maps (orz) makes greedy match "who's nearest to anything" not "who finishes soonest". No global optimum. doc-claimed. |
| **MULTI_GREEDY** queue lookahead (qd) | implemented, NOT submitted; qd=1 NEUTRAL≈GREEDY-sw5 | qd=1 msw=5 = global opt on 8-scn ×MSEPIBTX, +11.2%/+6.2% to GREEDY(sw2); qd≥2 untested on warehouse | `improve.md:71-77`; config.hpp:1334 | qd=1 ≡ "GREEDY with sw=5 via safe codepath." qd≥2 (pre-claim chains) hypothesized for warehouse but never validated. No threshold-gating → risk on iron. doc-claimed. |
| **CONGESTION_GREEDY** zone-load penalty (16×16) | implemented, NOT submitted; effectively FAIL | "congestion_share не двигался → шум" | `HANDOFF.md:37`; `lookahead_FINAL.md:36`; `literature.reviewed.md:189-200` | Congestion ≈0.93 is *structural* across ALL 9 schedulers (idle drops, cong doesn't). Pairwise cost has no per-cell slot. **Dead end — do NOT re-attempt congestion in get_dist.** CSV-backed (congestion clusters), the zone-greedy itself doc-claimed. |
| **SSP_GREEDY** min-cost-flow (SSP+potentials, top-K bipartite) | implemented, NOT submitted | none | `schedulers.md:100-104`; `improve.md:79` | "Conceptually the niche of TOPK_HUN, low info-value." Never benched. doc-claimed (no data). |
| **LNS / LNS2** anytime improver, persistent warm-start, P95/SOFT_MAKESPAN objectives | submitted #15/#16; FAIL on S-track | #15 = 6.538 (−0.296 vs #14); #16 PARALLEL = 6.389 (30-thread overhead on fast reschedules); wins fulfill-A/room-A/maze-B at budget ≥3000ms | `improve.md:58-63`; `schedulers.md:106-128` | Helps only where there's lots of budget for passes (action_cost=5 maps). On fast S-track reschedules the LNS/parallel overhead loses. doc-claimed. |
| **Lookahead pool** (claim soon-to-free busy robots into the Hungarian, no write-back). Adaptive K=pct%×free_tasks | implemented (commit 2170aa5), flag default-off; **WIN on bench, but UNVALIDATED on eval** | pct=20 → +5.6% raw-sum finished (simple+tunel+dense, n=3 median); honest *paired* ≈+4.6%; drivers rand-C +13.1%, rand-A +5.1%, tunel +6%; room-A −1.7% | `lookahead_FINAL.md`; `HANDOFF.md:13-30`; `FINDINGS_RANKED.md` (n=3 `lookahead_confirm_medians.csv` reproduces) | **CSV-backed** (only n=3 file). BUT FINDINGS_RANKED imp-5: gain is raw-task SUM dominated by rand (4 rand maps ≈80% of SUM), measured on 5/11 eval overlap, at threads=1 hiding a 4.5–6.75× scheduler slowdown. **On capped per-map eval score the verdict may flip — not yet re-scored.** Not in submission. |
| **Lookahead queue_depth ≥2** (pre-claim D-chains) | tried, FAIL | dense −3…−8%; pct20 d2 −5.1%, d3 −10.7%; helps only maze-A (+12%) | `lookahead_FINAL.md:33`; `FINDINGS_RANKED.md:49`; `literature.reviewed.md:170-187` | Over-reservation: one task per agent is a hard framework constraint; pre-claim removes tasks from pool but the busy agent never serves the chain. CSV-backed (`queue_depth_x_pct.csv`). Dead end as default. |
| **Lookahead offset_weight >1** (wait penalty) | tried, FAIL global / map-split candidate | TOTAL ow2 −3.8%, ow8 −3.1%; but MAZE ow2 +9.5%, ROOM +1.4%, RANDOM −4.0% | `lookahead_FINAL.md:34`; `literature.reviewed.md:122-143` (`offset_weight_sweep.csv`) | Clean map-family tradeoff: helps maze/room, kills random. Global = net negative. **Map-gated (not-RANDOM) re-run is the half-done experiment.** CSV-backed. |
| **reassign (synchronous, default planner)** | tried, FAIL hard | −63% on rand-A; reassign_cap collapse fulfill-A −80% without cap | `HANDOFF.md:50-62`; `background_iter_results.md:165-210` | Budget-bloat: ~whole fleet becomes free each tick → rebuild_dp eats budget → Hungarian times out → fallback garbage. **Only viable with BACKGROUND mode (no hard TL) + reassign_cap.** CSV-backed (`reassign_on_off.csv`). |
| **SCHEDULER_ENABLE_REASSIGN (old compile flag)** | was architecturally DEAD | reassignment_rate=0 on every CSV row | `FINDINGS_RANKED.md:40` (#9) | `prepare_robots_and_task_pool` re-pinned every owned task `is_taken=true`, neutralizing the Manhattan>2 unpin. Fixed later into the runtime `enable_reassign` flag. CSV-backed (rate=0). |
| **BACKGROUND scheduler mode** (async snapshot thread) | implemented + promoted to default; **WIN (with EPIBTX planner)** | clean BG (no reassign) = +2.1% vs DEFAULT, 0 errors; BG+reassign+guard6+cap3000: dense +17–19%, fulfill-B +25.6–28.8%, fulfill-A +62.9–64.9% | `background_iter_results.md` (benches 3–7, CSV-backed by per-map tables); `HANDOFF.md:65-110` | Wins via (1) critical-path offload (anytime planner gets full budget) + (2) reassign enabler. Crash `std::out_of_range .at(0)` root-caused (invalid t_id → `Entry.cpp:58`) and fixed via robust rebuild-apply. **CAVEAT: these wins are with the EPIBTX flagship planner; on DEFAULT planner (real S-track) BG+reassign = 5.295 < plain 5.310 (#35).** |
| **stability_bonus** (anti-flip-flop, subtract from current-task cost) | tried, trade-off / mostly neutral | cuts errors 16k→4k but throughput melts with it; was no-op until robot_prev_task fix | `background_iter_results.md:86-142` | Errors are intrinsically coupled to reassign churn. Superseded by about-to-open guard (point fix). CSV-backed (bench 6 table). |
| **about-to-open guard** (`bg_reassign_guard`, pin near-open tasks) | implemented, promoted to default (=6); WIN | guard=6 → errors 15627→4 (−99.97%), +18% vs DEFAULT | `background_iter_results.md:144-163` (bench 7 table) | Kills lag(apply→validate) errors without touching far profitable reassigns. CSV-backed. |
| **reassign_cap** (cap reassignable to top-N by Manhattan) | implemented, promoted to default (=3000); WIN/critical | cap=1500 turned fulfill-A −80.9% → +64.9%; cap=3000 = dense +19% (no bind) + fulfill-A +62.9% | `background_iter_results.md:230-260` (CSV-backed cap sweep) | Without cap, fulfill-A 10k → rebuild_dp 995ms budget-pin → 8 schedules / 300 ticks → collapse. cap=3000 > dense 1500 (no bind) but < fulfill 5–10k (tames bloat). CSV-backed. |
| **lookahead inside BACKGROUND** | tried, FAIL | −8% on dense | `background_iter_results.md:106`; `lookahead_FINAL` (BG ctx) | Stale snapshot breaks the hold-task timing; reassign replaces it. Keep OFF in BG. CSV-backed (bench 4 table). |

---

## PART E — Why #35 (BG+reassign on DEFAULT planner) regressed vs #14

`submission.md` header (the #35 note): **#35 S-track = Total 63197 / 5.295, which does NOT beat
plain TOPK_HUN #14 = 5.310.** warehouse regresses on the DEFAULT planner. The conclusion recorded
there: the +18/+28/+63% BG+reassign breakthrough is **synergy EPIBTX+BG+reassign**, not the
scheduler alone — on the weak DEFAULT planner the reassign-to-nearest gains don't materialize
(stock PIBT can't exploit the tighter assignments / warehouse congestion dominates). #35 also
*raised* iron max_global 70455→70743 (hurting everyone's iron score). Only LH on S-track epoch:
orz #25. This is the central cautionary tale: **S-track gains MUST be measured with planner=DEFAULT,
because our flagship-planner wins do not transfer.**

---

## PART F — Ideas PROPOSED-but-NOT-DONE (ranked, with rationale)

From `improve.md` §A–F, `HANDOFF.md` §4–5, `FINDINGS_RANKED.md`, `analysis/literature*.md`,
`analysis/ideas-algo*.md`. Highest value-per-risk first.

1. **Re-score the lookahead win on capped per-map score, on the REAL eval maps, under eval
   threading** (`FINDINGS_RANKED.md:32-34`, imp 5). This is a *gate*, not an idea — the entire
   +5.6% arc optimized raw-task SUM on a rand-heavy non-eval bench at threads=1. Run lookahead
   pct{0,10,15,20} on iron/orz/bos/fulfill-B/C with planner=DEFAULT, threads as eval, then
   `recompute_submission_scores.py`. iron first (zero task surplus = max pre-claim starvation risk).

2. **Margin-gated claim** `LORR_TOPK_HUNGARIAN_CLAIM_MARGIN` (`FINDINGS_RANKED.md:38` #7, imp 4):
   a busy lookahead agent keeps a claimed task only if it beats the best FREE robot by Δ. No
   `claim_margin` field exists → margin=0 is byte-identical. Fixes the one-tick claim waste
   (`#6`, the load-bearing mechanism behind both the win and the high-pct room collapse) and the
   room −1.7% regression. Sweep margin{0,10,20,50}×pct20. Est +1–3%. Also the principled way to
   revive reassign.

3. **Horizon / map-gated K** (`FINDINGS_RANKED.md:39` #8, imp 4; `literature.reviewed.md:53-80`):
   select busy robots by `remaining ≤ H` (the `remaining` qty is already computed,
   `topk_hungarian_greedy_scheduler.cpp:147-152`, partial_sort :160) instead of a single global
   pct. Self-scales: recovers fulfill (pct20→K1000 = −1.4%) and rand-D (−4.1%) while keeping the
   cross-map gain. Config-only, fully reversible, highest value/risk. Also gate `lookahead_pct` by
   map-type via the `*_RANDOM_ONLY` convention (rand ~20, fulfill/rand-D smaller).

4. **Regret-ordered greedy fallback (RMCA-style)** (`FINDINGS_RANKED.md:46,48` #15/#17, imp 2-3;
   `literature.md:177-180`): the Hungarian is anytime-with-deadline → on big ticks it falls back to
   nearest-first greedy, which is NOT globally optimal. Order claims (and the fallback) by descending
   relative regret (best − 2nd-best); `dp` rows are pre-sorted so it's ~60-80 lines, no write-back /
   reassign-race. Classic few-% lever. **This is the most-cited guess for what the competitor does**
   (RMCA = the 2024 LoRR-winner "GRAND" task-assignment, `ideas-algo.md:5,84`).

5. **Map-gated offset_weight (not-RANDOM)** (`literature.reviewed.md:226-232` M3, imp 2): the
   offset_weight sweep already isolates the sign per family (maze/room +, random −). The missing step
   is trivial — gate `offset_weight` to non-random maps via inverted `*_RANDOM_ONLY` and re-run n≥3.
   Half-done experiment, low risk.

6. **min-over-4-source-dirs HM helper** (`FINDINGS_RANKED.md:44` #13, imp 3): lookahead head/waypoint/
   queue-reseed hardcode `get_node(Position(cell,0))` (dir 0) at `topk_hungarian_greedy_scheduler.cpp`
   :169/:215/:149/:413 → systematic source-side rotation-cost bias (HM build_row is multi-source over
   all 4 orientations). Biases which busy robots become candidates. Bundle with #2 to sharpen its margin.

7. **Zone-decomposition Hungarian for N≥threshold** (`improve.md:183-185` §D, imp medium-high): on
   warehouse/iron/orz, run honest Hungarian inside zones (N_zone ≪ 2000) instead of greedy heap
   fallback, 4–16 zones in parallel. Could recover the big maps where TOPK currently degrades to heap.
   Not implemented; no data.

8. **Bug to fix before queue_depth≥2 is ever default** (`FINDINGS_RANKED.md:41` #10): `solve_greedy_heap`'s
   `task_still_free` doesn't check `task_to_robot` → ASSERT 508 hard-exit if free_robots≥2000 AND
   queue preclaim. Currently latent (queue sweeps maxed at 1500 agents) and behind a data-rejected
   default-off feature → no production exposure, but a real footgun.

**Explicitly do NOT do** (`improve.md:253-257`, memory, FINDINGS_RANKED): no per-map_type scheduler
dispatch (one scheduler for all 11 maps); no planner warm-start framing; do NOT revive
pairwise-congestion cost in get_dist (dead end, structural cong); do NOT revive global queue_depth≥2
or global offset_weight>1; "reassign a busy robot to a better task" via the OLD compile flag is
architecturally inert — only the no-write-back lookahead claim or the BG-mode runtime reassign can
steer busy robots.

---

## PART G — Explicit competitor analysis already in the repo

- **The headline gap** (`improve.md:4-15`): competitor S-track 7.628 (90 487 tasks, 1 LH on orz) at
  the 2026-05-06 epoch, gap +1.217 over our #14=6.834. Competitor especially strong on warehouse
  (fulfill-A/B/C max grew +3157/+9845/+5016) and took LH on orz. Later (2026-05-10) a *stronger* new
  competitor at 9.507 appeared (`submission.md:~30`), dominating big-N maps: iron 53827/0.934 (we
  had 0), fulfill-B 67322/1.000 (vs our 23k, 2.7× gap), bos/fulfill-A/C all −0.2…−0.4. The brief's
  current 6.345 competitor vs our 5.295/5.310 is the present S-track epoch.

- **Two anonymous S-track postings dissected** (`improve.md:25-42`, "S-track #A" total 7.847 and
  "S-track #B" 7.704, both vs our default a9dfe00). Per-map deltas show **only-scheduler** changes
  recover +1.4…+1.6 over default. Biggest niches: maze-A +90/+107%, orz +87%, iron +74% (#B made
  26368 iron tasks = +43% over our then-max 18431), maze-B +59%, fulfill-C +38%, bos +16-20%.
  Doc-claimed table (no CSV — these are competitor-server numbers, not ours).

- **Stated hypothesis for what the competitor does** (`improve.md:83-84`): "likely MULTI_GREEDY or
  CONGESTION_GREEDY." Lower confidence — neither was ever benched on S-track conditions; the
  literature lens instead points to **RMCA regret-ordered assignment** (2024 winner GRAND,
  `ideas-algo.md:5,84`; `literature.md:177-180,245`) and **WPPL/Pikachu** (DiligentPanda/MAPF-LRR2023,
  the public LoRR reference, free-agents-only greedy/flow assignment, `literature.reviewed.md:217-224`)
  as the concrete public solutions to diff against. None have been ported/mapped yet (`FINDINGS_RANKED.md:54`).

- **Action item** `improve.md:221-223`: read LoRR-2024/2025 public Scheduling-Track winner repos
  (leagueofrobotrunners.org/leaderboard) and port ideas. Not yet done in-repo.

---

## Doc-vs-code corrections found this pass (report separately)

1. **HANDOFF.md / lookahead_FINAL.md "all flags default-off, flagship byte-identical" is STALE.**
   Current `config.hpp` kDefaults already ships `mode=BACKGROUND`, `enable_reassign=true`,
   `bg_reassign_guard=6`, `reassign_cap=3000` (config.hpp:1314,1424-1428). The scheduler default is
   NOT plain TOPK_HUN anymore. (lookahead IS still off: k/pct/base/queue/offset all 0/1.)
2. `config.hpp:751` `// default 3` comment is stale — actual topk `source_weight=5` (config.hpp:1341).
   Already flagged in `literature.reviewed.md:89-92`.
3. `scripts/benchmark.py:295` comment "throughput.finished = numTaskFinished" is stale/wrong — they
   differ 2-3× on warehouse; the competition objective is `numTaskFinished` (benchmark.py:1952), read
   via the `finished tasks` CSV column, NOT `throughput.finished`. Flagged `literature.reviewed.md:14-49`.

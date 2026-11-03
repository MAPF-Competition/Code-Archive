# Iter3 ideas — rand bottleneck / >2% lever (synthesis, code-grounded)

> Synthesizer pass over 3 lenses (L1-rand-bottleneck, L2-effective-sweeps,
> L3-perf-hotpath). Every load-bearing claim below was re-verified against the
> actual code on 2026-06-29 (file:line cited). Baseline to beat: dense d3
> SYNC_STEP, 10k, real pDelay, fair A/B (only the flag flips):
> **EPIBTX_LNS ≈ 110k finished**, dense TOTAL noise floor **~1.5% within-run**
> (two identical baselines diverged 1.44% in ONE run, iter2_results.md:55-62).
> Detectable lever must be **>2% on the rand-dominated total** (rand ≈ 71k/110k).

---

## Verdict

**NO credible >2% planner lever in this findings batch.** The entire batch rests
on one premise — *"EPIBTX_LNS is budget-bound on rand, so faster/fewer-but-smarter
sweeps → more effective LNS work → >2%."* **That premise is FALSE on rand, verified
by two prior code+data notes:**

1. `readme/planners/epibtx_astar.md:81-82` (verified, 2-run): on rand-C the search
   has **"unlimited budget, рекурсия добегает"** — recursion *finishes*; rand is
   **not** sweep-starved. Where budget-pruning could help is **fulfill/iron**, not
   rand.
2. `readme/planners/epibtx_solve_passes_2026-06-26.md:67`: `EPIBTX_LNS: solve_ms НЕ
   released (budget-bound, всегда выжигает весь budget) → speedup = 0`. The LNS
   *does* burn the whole budget — but the solve loop (epibtx_lns.cpp:484-504)
   **converges first** (`strict_converged` when a sweep stops improving), then
   spends the remaining budget on annealing-escape + reshuffle. "Burns budget" =
   "converged then explored without improvement", **not** "the greedy seed was left
   barely-optimized." A faster hot path on an already-converged hill-climb yields
   **no quality gain** — it just reaches the same plateau sooner and anneals longer
   (and annealing is already net-neutral on dense; iter2 best_incumbent/anneal is
   default-off).

So "more effective sweeps per budget" cannot move the rand total: rand already does
enough sweeps to converge. The natural counter-experiment confirms the *direction*:
when base depth is raised (d5/d6) the sweep budget IS starved and rand **collapses**
(`depth_passes_SESSION_2026-06-26.md:35`: "глубже base морит LNS-свипы; d6 SYNC
rand-C = краш") — i.e. sweep count matters only once you cripple it; at the shipped
d3 it's past the knee of the curve.

Independent kills:
- **L4/hot-path speedup axis is already proven NEUTRAL.** Memory
  `project_epibtx_lns_speedup_occ_gate` (verified): occ-bitset fast-reject in
  `get_used` was byte-identical and **NEUTRAL in prod** — `get_used` is memory-bound
  / in-cache; "SIMD/prefetch/bitset — все мимо". Density-gating LNS sweeps actively
  **HURT** throughput. Every L1/L3 "make get_used / try_build cheaper" idea walks
  into this exact wall.
- **get_used is already O(depth=3) of pure table reads**, not a horizon scan.
  `for_each_op_reservation` (epibtx.cpp:166-189) loops `depth` (=3 default,
  config.hpp:128) over **precomputed** `Graph::ActionReservation` lists —
  "Никакого вычисления ресурсов в hot-path — только чтение" (epibtx.cpp:173-175).
  Findings that assume get_used iterates "100-1000s of slots" / "the full horizon"
  (#10/L3, #6/L3) are **factually wrong about the cost model**.
- **L1 build-order / L3 scoring axis is EXHAUSTED** (`improvement_backlog.md`,
  autoresearch iter1, verified): 3 principled dense-scoring attempts all missed
  (zero-predict −40%, congestion-band flat, inter-pass yield flat); diagnosis is
  rand-WAIT is **genuine** priority-PIBT local optimum at ~37% open-density, not a
  ranking artifact. Score path is saturated with knobs (`robot_power_exponent=3.0`,
  `stuck_lambda`+5 modes, `dist_compress`×3, `obj_path_progress`, `stuck_tiebreak`,
  `gait_tiebreak`, …) — most L1/L3 ideas are "tune an existing knob".
- **The single un-exhausted axis (L2 multi-agent destroy) was already tested in
  iter2 and is WITHIN-NOISE on total**: K3 +0.69% (2-run, top edge of noise), K2
  −0.09%, K5 −0.06% (iter2_results.md:55-75). tunnel is real (+2.5%) but tunnel is
  ~5k/110k → invisible on the rand-dominated total.

**Honest bottom line:** the flagship EPIBTX_LNS is **near-ceiling on open-dense
rand**, which dominates the total. The rand WAIT is a genuine PIBT local optimum
(coordination-limited, not search-budget-limited), so neither (a) faster sweeps nor
(b) smarter sweep-budget allocation can move it >2%. No idea in this batch clears the
bar.

---

## TOP candidate

**None clears >2%.** If forced to spend one implement slot, the *least-bad* (and the
only one that targets the actual failure mode rather than a falsified premise) is
below — but it is flagged **expected within-noise on total**, run only as a
diagnostic, not as a submit candidate.

### (diagnostic, not submit) Confirm rand is converged, not starved — read the data we ALREADY emit
**There is no data gap.** `diag_lns_sweeps` is already plumbed into the result/CSV
(`planner_dispatch.hpp:57`, `planner_dispatch.cpp:941`, getter
`epibtx_lns.hpp:81`), and `diag_recursion_total` too. The findings repeatedly claim
"undetectable without lns_sweeps_ instrumentation" — that instrumentation **exists**.
**First step (zero code):** pull `diag_lns_sweeps` / `recursion_total` from an
existing dense-rand CSV (or one fresh `run_remote.sh` rand-C run, p64×t1, d3,
SYNC_STEP). If sweeps-per-boundary is large (≫ a handful) and score-delta of late
sweeps ≈ 0, the budget-bound hypothesis is **empirically dead** and the whole L1/L2/L3
"effective-sweep" family is closed without burning an A/B per idea. This is the
honest move: the premise is checkable from data we collect today.

If (against the two prior notes) sweeps turn out to be 1–3 with large remaining
score-headroom, the *only* idea worth trying is **convergence-triage skip**
(findings #2 / #6-L2): track agents that returned `FAILED` (epibtx_lns.cpp:296) and
skip them next sweep unless a conflict-partner moved — reusing existing `visited` /
`desires` snapshots. Flag `LORR_LNS_TRIAGE_SKIP` (default-off, byte-identical).
Effort ~50 lines. **But ship-probability is low** given the verified
"recursion добегает" note.

---

## Ranked findings

Ranked strictly by ">2% potential on the rand-dominated dense total". Everything is
2 or below; nothing is a 3+.

| # | finding (lens) | rank | >2% on rand total? | noise_assessment (verified) |
|---|---|---|---|---|
| 2 | Per-agent triage / skip FAILED agents (L1, L2-#6) | **best-of-bad** | unlikely | Mechanically the only idea that *could* matter IF rand were sweep-starved. But `epibtx_astar.md:81` says recursion finishes on rand → skipping converged agents buys budget that has nothing left to do. Expect within-noise on total. Diagnostic-gate it on `diag_lns_sweeps` first. |
| 7 (L2) | Priority-ordered re-opt within sweep (easiest-first) | low | no | Greedy reorder of a converged search; finding's own noise_assessment admits "LIKELY WITHIN-NOISE", and reorder can cascade WAIT. Shuffle exists for diversity (epibtx_lns.cpp:492); replacing it risks portfolio diversity for no total gain. |
| 4 (L1) | Memoize failed-op / blocker set per agent | low | no | Walks straight into the proven-NEUTRAL `get_used` speedup wall (occ-bitset memory). get_used is O(3) table reads; memoization overhead ≈ the work saved. |
| 1 (L1) | try_build recursion cost limits sweep count | low | no | Restates the (falsified) budget premise. No mechanism, just "if sweeps are 1–3…". `diag_lns_sweeps` already answers this. |
| 5 (L1) | Budget-bound sweep count "confirmed indirectly" | n/a | no | Not an idea — an inference, and the inference is **wrong** per `epibtx_astar.md:81` (rand recursion finishes). Claims a data gap that doesn't exist (`diag_lns_sweeps` is emitted). |
| 9 (L2) | Per-sweep early-stop on zero improvement | low | no | Finding's own verdict "LIKELY WITHIN-NOISE". `strict_converged` already detects the plateau (epibtx_lns.cpp:500-502) and switches to anneal; this would just stop earlier and waste budget that's currently (harmlessly) annealing. |
| 11 (L3) | Skip recompute_objective_unbiased when desires unchanged | low | no | `recompute_objective_unbiased` (epibtx_score.cpp:657-661) is called **once per solve()** on the persistent-reuse path (planner_dispatch.cpp:893-896 → epibtx_lns.cpp:440-442), NOT per STEP-boundary-inside-solve as the finding claims. It's one preprocess, already parallelized over `threads_`. On dense p64×t1, threads_=1, but it's still one pass; "10 boundaries × recompute" is a misread of the call graph. Speedup (if any) = NEUTRAL hot-path axis. |
| 3 (L1) | Unbounded recursion depth / hard cap | low | no | Finding admits "on rand chains short → low impact" and "already-tried (multi_conflict)". `try_build` already has revisit-limit guards (epibtx_lns.cpp:237-244) and time check (191). No lever. |
| 8 (L2) | Cheaper cluster-destroy (spatial hash) | reject | no | Optimizes the **already-within-noise** cluster-destroy (iter2: K2/K5 ≈ 0). Fine-tuning a marginal lever ≠ >2%. |
| 10 (L3) | get_used early-exit / amortized conflict closure | reject | no | Premised on get_used being a heavy slot-scan; **it is O(depth=3) precomputed reads** (epibtx.cpp:166-189). occ-bitset already proved this axis NEUTRAL/memory-bound. Closure cache adds invalidation fragility on every push (epibtx.cpp:253). |
| 13 (L3) | Per-pass shuffle is wasteful | reject | no | Finding's own verdict "within-noise (1–1.5% of planner time)" and "won't change quality". Shuffle is intentional portfolio diversity; removing it risks correctness of exploration for ~0 gain. |
| 12 (L3) | init_smart_dist_dp parallel but recomputes per-op | reject | no | Finding admits "likely within-noise; parallelization already amortizes". |
| 14 (L3) | robot_desires sort overhead | reject | no | Finding admits "within-noise; M·logM ≪ N·ops". (Also: the reverse+stable_sort at epibtx.cpp:1328-1329 is correct, not a bug — ascending smart_dist = best-first.) |

---

## Rejected / factually-wrong claims (do not re-propose)

- **"compute_op_paths runs TWICE inside get_smart_dist_IMPL"** (finding #9-L3 /
  "init_smart_dist_dp ... paths computed TWICE"): **FALSE.** Paths are computed once
  in the `init_smart_dist_dp` worker into `local_op_nodes_/edges_/poses_`
  (epibtx.cpp:1277-1281); `get_smart_dist_IMPL` only **reads** the cache via
  `op_nodes_path` → `local_op_nodes_[idx]` (epibtx_score.cpp:10, epibtx.cpp:43-46).
  No double-compute. No lever.
- **"get_used iterates the full horizon / 100-1000s of slots / is CPU-bound"**
  (#6-L3, #10-L3): **FALSE.** `for_each_op_reservation` is O(depth=3) over
  precomputed `ActionReservation` lists (epibtx.cpp:166-189, config.hpp:128). And
  the get_used speedup axis is verified NEUTRAL/memory-bound
  (`project_epibtx_lns_speedup_occ_gate`).
- **"No lns_sweeps_ data exists / undetectable without instrumentation"** (#1, #2,
  #5 noise_assessments): **FALSE.** `diag_lns_sweeps` + `diag_recursion_total` are
  emitted to the result struct and CSV (planner_dispatch.hpp:57,
  planner_dispatch.cpp:941, epibtx_lns.hpp:81). The data is already collected.
- **"recompute_objective_unbiased runs per STEP boundary, ~10× per solve"** (#11-L3):
  **FALSE.** It runs **once** at the top of each `solve()` on the warm-start path
  (epibtx_lns.cpp:440-442), gated on `op_inherit && inherit_bias_active_`.
- **Budget-bound rand premise** (the spine of L1 + half of L2): contradicted by
  `epibtx_astar.md:81` ("rand-C unlimited budget, рекурсия добегает") and the
  d5/d6-collapse counter-test. rand WAIT is a **genuine PIBT coordination local
  optimum** (improvement_backlog.md), not a search-budget shortage.
- **cluster-destroy and its optimizations** (#8-L2): already iter2 (within-noise on
  total, code shipped default-off as `LORR_LNS_CLUSTER_DESTROY`). Closed.
- Per-tick reservation / param-wait, occ-bitset speedup, density-gate, spatial
  multi-agent destroy: all DEAD per HARD CONTEXT — none re-proposed here.

---
## Эмпирическое подтверждение (diag из существующего dense CSV, без прогона)
rand-A/C `planner.active.lns_sweeps_avg` = **30-40 свипов/boundary** (max 62-122),
recursion_avg ~750-860. LNS делает 30-40 ПОЛНЫХ проходов по 1500 агентам за boundary —
хилл-климб давно конвергирует (strict_converged), дальше аннилинг. **rand НЕ
sweep-starved** → budget-bound гипотеза ЗАКРЫТА эмпирически. Плато rand = coordination
local optimum (PIBT-style one-step greedy), НЕ дефицит поиска. Ни faster, ни smarter
свипы не двигают rand >2%. Флагман near-ceiling на dense. ВЕРДИКТ iter3: нет credible
>2% планерного рычага.

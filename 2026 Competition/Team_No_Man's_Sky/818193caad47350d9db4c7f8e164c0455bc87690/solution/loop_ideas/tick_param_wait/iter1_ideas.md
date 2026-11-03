# Iter1 ideas — tick + param-wait (EPIBTX3 / EPIBTX3_LNS)

> **RECOMMENDED FIRST IMPLEMENTATION (after EPIBTX_TICK_LNS scaffolding):**
> **Fix `time_slots_` sizing + kill the silent truncation in `for_each_reservation`,
> THEN add param-wait as a shift-aware `base` offset inside the same iterator.**
> Concretely: (1) enlarge `time_slots_` to `depth × action_cost_ + depth × wait_cap`
> and size `used_pos`/`used_edge` to match (epibtx_tick.cpp:411,414-416); (2) replace
> the silent `if (last_slot >= time_slots) return;` (epibtx_tick.cpp:146-148) with an
> `ASSERT` so any sizing miss fails loud instead of leaving slots unreserved; (3) thread
> a per-robot `(wait_position, wait_duration)` into `for_each_reservation` and compute
> `base = logical_d × action_cost + cumulative_wait_before_d`. This is the smallest
> correct step that unlocks the whole hypothesis, and it is **mandatory before** any
> W(k) enumeration — without it, param-wait silently drops reservations and produces
> collisions. It is byte-identical at `wait_cap=0`.
>
> **Scope note (verified):** `EPIBTX_TICK_LNS` **already exists**
> (`src/planner/epibtx_tick/epibtx_tick_lns.{hpp,cpp}`, class `EPIBTX_TICK_LNS : public
> EPIBTX_TICK`, in `PlannerType` at info.hpp:157) — the spec's "его НЕТ" is stale. So
> "build EPIBTX3 / EPIBTX3_LNS" = extend `EPIBTX_TICK`(+`_LNS`) with W(k) behind a flag,
> NOT new files. There are **two** per-tick reservation codepaths (see Full findings);
> build param-wait on the **standalone `EPIBTX_TICK`** path (cleaner, self-contained
> iterator), not the in-EPIBTX `reservation_mode_==1` path.

---

## Ranked shortlist (top picks for next implement step)

| rank | title | lens | impact | effort | risk | flag | one-line mechanism |
|------|-------|------|--------|--------|------|------|--------------------|
| 1 | Fix `time_slots_` under-sizing for param-wait (+ matching `used_pos/used_edge`) | L3-bugs | high | low | low* | `LORR_EPIBTX_TICK_WAIT_CAP` | `time_slots_ = depth×ac + depth×wait_cap`; size vectors to match — prerequisite for any W(k) |
| 2 | Replace silent truncation in `for_each_reservation` with ASSERT | L3-bugs | high | low | low | (same) | swap `if(last_slot>=time_slots) return;` → ASSERT so dropped reservations fail loud |
| 3 | Shift-aware tick enumeration: `base += cumulative_wait_before_d` | L2 | high | med | med | `LORR_EPIBTX_TICK_PARAM_WAIT` | track running wait offset in the d-loop; moves after a W(k) shift forward by k ticks |
| 4 | Enumerate robot_desires with W(k) variants (journaling table) | L2 | high | med | med | + `LORR_..._WAIT_CAP` | per-(base_op, wait_pos, wait_dur) virtual candidates; lookup table, not re-encoded ops |
| 5 | Reuse `get_used/add_path/remove_path` via shifted-`base` iterator | L2 | high | low | low | (derived) | lambda bodies unchanged; only `for_each_reservation` signature/`base` math change |
| 6 | `chain_dead_end_strict` env-flag A/B on tunnel (already implemented) | L1 | med | low | med | `LORR_EPIBTX_CHAIN_DEAD_END_STRICT` (exists) | measure tunnel gridlock from false multi-conflict "alternatives" — flip on if it helps |
| 7 | LNS per-sweep revisit reset (rand revisit already exists) | L1 | med | low | low | `LORR_EPIBTX_LNS_RAND_REVISIT` (exists, EPIBTX_LNS only) | give same agent fresh push-depth each sweep → reach bottleneck from new angles |
| 8 | Flatten `EPIBTX_TICK` jagged `vector<vector>` → flat reservation | L4 | med | med | med | `LORR_EPIBTX_TICK_FLATTEN_RESERVATION` | `EPIBTX_TICK` uses jagged `vector<vector<uint32_t>>`; flat `(pos×slots+slot)` cuts cache misses |
| 9 | Reorder candidates: promote direct-progress ops to front | L1 | med | low | med | `LORR_EPIBTX_EARLY_PROGRESS_GATE` | bring ops landing on/near target in d=0..2 to front of robot_desires → accept-first-try |
| 10 | Lazy `recompute_objective_unbiased` skip for LNS warm-start | L4 | med | low | med | `LORR_EPIBTX_LNS_LAZY_OBJECTIVE_RECOMPUTE` | skip full smart_dist DP rebuild on inherited boundary; flagship-perf, not tick-specific |

\* rank-1 is low-risk **only at `wait_cap=0`** (byte-identical, vectors sized exactly as today). Once `wait_cap>0` it is the load-bearing correctness fix, so it must land with adversarial hand-traced tunnel checks.

**Tunnel/bottleneck weighting applied:** ranks 1–5 (the param-wait core) and 6 (chain-dead-end on tunnel gridlock) are exactly the levers that should move the tunnel map, where tick-streaming wins most. Pure-perf ideas (8, 10) and generic enumeration tweaks (9, 7) rank below the correctness+mechanism core because they don't directly buy throughput on the bottleneck.

---

## Param-wait design (EPIBTX3) — consolidated cleanest approach

Built on the **standalone `EPIBTX_TICK`** (epibtx_tick.cpp/.hpp). All steps gated by
`LORR_EPIBTX_TICK_PARAM_WAIT` (mode switch, default off) + `LORR_EPIBTX_TICK_WAIT_CAP`
(0..N, default 0). At `wait_cap=0` the path must be byte-identical to current
`EPIBTX_TICK`.

**Key verified constraint that corrects the raw L2 design:** `for_each_reservation`
(epibtx_tick.cpp:128-183) is a free function in an anonymous namespace that receives
only `desired` (a `uint32_t` op index) and reads geometry from the **static global op
pool** via `oneshot_nodes_path(node, op)` / `oneshot_poses_path(node, op)`
(operations_map.hpp:23,25). So the L2 claim "get_used/add_path/remove_path need ZERO
changes" is **only half true**: the lambda *bodies* are unchanged, but you MUST thread
the wait params into `for_each_reservation` (new args or per-robot side arrays) and into
its three call sites. The path geometry (which cells/edges) is identical to the base op
— **only the `base` tick offset shifts** — so no new path precompute is needed.

**Step 1 — Capacity (do FIRST, rank 1+2).**
- `time_slots_ = depth * action_cost_ + depth * wait_cap_` (was `depth * action_cost_`
  at epibtx_tick.cpp:411). `depth * wait_cap` is the safe worst case (a wait of `cap`
  before every move).
- Size `used_pos`/`used_edge` with the new `time_slots_` (epibtx_tick.cpp:414-416) — they
  already scale off `time_slots_`, so fixing the formula fixes them automatically.
- Replace silent early-return `if (last_slot >= time_slots) return;`
  (epibtx_tick.cpp:146-148) with `ASSERT(last_slot < time_slots, ...)`. With correct
  sizing this never fires; if it does, it's a sizing bug caught immediately instead of a
  silent collision. Also remove/justify the silent `slot >= ...size()` skips in
  `reserve_skipped_full` (epibtx_tick.cpp:430-431,441-442) once bounds are guaranteed.

**Step 2 — Wait journaling table (rank 4).**
- Add member (active only when flag on): `std::vector<WaitParam> wait_params_;` where
  `WaitParam = {uint32_t base_op, uint8_t wait_pos, uint8_t wait_dur}`. Index = "virtual
  op id". A clean lookup table beats re-encoding op ids arithmetically (no decode bugs).
- During `EPIBTX_TICK` ctor (after `robot_desires` build, epibtx_tick.cpp:551-586),
  expand each base candidate into siblings: for each insertion position `p ∈ [0, depth]`
  and each `k ∈ [1, wait_cap]`, append a virtual id to `robot_desires[r]`. Prune `k`
  that pushes any move past `time_slots_` (cheap pre-filter).
- At `wait_cap=0` the expansion is empty → `robot_desires` identical to today.

**Step 3 — Shift-aware iterator (rank 3+5).**
- Change `for_each_reservation` to accept `(wait_pos, wait_dur)` (or look them up from
  `wait_params_[desired]` when `desired` is a virtual id). In the d-loop
  (epibtx_tick.cpp:140-182) keep a running `cumulative_wait`:
  `base = d * action_cost + cumulative_wait;` and when the *inserted* wait sits at
  position `d`, reserve the agent's vertex for `wait_dur` ticks at `[base, base+wait_dur-1]`
  then add `wait_dur` to `cumulative_wait` before the move at `d`. Mirror the existing
  R/C/W vertex-hold semantics for the inserted pause.
- **Edge case (from L2 correctness_note):** a wait at the END (after the last move) adds
  no shift — guard the cumulative add so trailing W(k) is a no-op on `base`.
- The three callers (`get_used` 201, `add_path` 260, `remove_path` 287) pass the same
  wait params; their lambdas are untouched, preserving the add/remove symmetry that the
  push-chain rollback in `build_impl` (epibtx_tick.cpp:336-361) relies on.

**Step 4 — Pruning / cap.** Keep `wait_cap_` small (1–2) by default-when-enabled; the
candidate count is `O(base_ops × depth × wait_cap)`. `build_impl`'s existing
`revisit`/`visited_num` budget (epibtx_tick.cpp:340-341) already bounds recursion, so the
main cost is the per-agent candidate scan — the `k`-out-of-range pre-filter in Step 2
keeps it bounded.

**Step 5 — EPIBTX3_LNS.** `EPIBTX_TICK_LNS` already inherits `EPIBTX_TICK`
(epibtx_tick_lns.hpp:18) and its `try_build` iterates `robot_desires[r]`
(epibtx_tick_lns.cpp:41) over the inherited `get_used/add_path/remove_path`. So once
param-wait lives in the base iterator, **EPIBTX3_LNS gets it for free** — the W(k)
candidates flow through the same `robot_desires`/reservation path. No LNS-specific change
beyond enabling the flag.

---

## Bugs / correctness to fix first (from L3)

All four are **latent — they only bite once `wait_cap>0`** (byte-identical at 0), but
they are the reason param-wait can't be added naively. Verified by reading both tick
iterators (the bugs exist in **both** the standalone `EPIBTX_TICK` and the in-EPIBTX
`for_each_tick_reservation`).

1. **`time_slots_` under-sizing** (epibtx_tick.cpp:411; epibtx.cpp:116-119 mirror).
   Formula allocates `depth × action_cost`, but param-wait total time is
   `Σ action_cost + Σ wait_dur`. Without enlargement, shifted `base` exceeds `time_slots`
   → silent truncation. **Fix = Step 1 above.** *high impact, low effort.*
2. **`used_pos`/`used_edge` not matching expanded `time_slots_`** (epibtx_tick.cpp:414-416;
   ASSERTs at 268/270, 295/297). If `time_slots_` grows but vectors don't, `add_path`
   asserts on out-of-range slot. **Auto-fixed by Step 1** (vectors size off `time_slots_`).
   *high impact, low effort.*
3. **Silent truncation in `for_each_reservation`** (epibtx_tick.cpp:145-148; mirror
   epibtx.cpp:116-119). `if (last_slot >= time_slots) return;` drops the current primitive
   AND all deeper ones with no signal → incomplete collision detection. **Fix = ASSERT
   (Step 1).** *high impact, med effort (must trace tunnel by hand).*
4. **`skipped_init_` partial reservation w/o bounds checking** (epibtx_tick.cpp:420-448,
   esp. 427-431). `reserve_skipped_full` silently skips out-of-range slots, but normal
   `add_path` asserts on them — asymmetric, and with param-wait a skipped agent's
   accumulated waits can exceed bounds, leaving slots open for collisions. **Fix:** after
   Step 1 guarantees sizing, the silent skips become unnecessary; make them ASSERTs or
   drop them. *med impact, med effort.*

**Lower-severity (depend on the above):**
- **mid-primitive path restoration asymmetry** in `build_impl` swap
  (epibtx_tick.cpp:336-361, 572-584): remove/restore is symmetric **only if** paths fit
  in `time_slots_`. Auto-safe once bugs 1–3 land. *med/med.*
- **degenerate FORWARD (action_cost=1) edge at boundary** (epibtx_tick.cpp:157-172):
  edge registered at `base`; if `base >= time_slots` the early-return skips it while the
  sim still moves. Auto-safe once sizing is correct. *low/low.*

**Correctness-note correction:** raw L1 idea #5 describes `chain_dead_end_strict` as a
"mode=1 baseline / mode=2" config — it is actually a **binary env flag** (`inline bool
chain_dead_end_strict()` at epibtx_internal.hpp:178), gating the `multi_is_alternative`
scan at epibtx_build.cpp:259-296. Treat it as an A/B toggle, not a 3-valued mode.

---

## Perf / refactor backlog (from L4)

- **Flatten reservation for `EPIBTX_TICK`** (rank 8). Correction to raw L4 #1: the
  **flagship EPIBTX** `used_pos`/`used_edge` are already `Matrix<uint32_t>`, a flat
  row-major buffer (matrix.hpp:137-139 `data_[row*cols_+col]`) — nothing to flatten there.
  The jagged layout is in the **standalone `EPIBTX_TICK`**: `std::vector<std::vector<
  uint32_t>> used_pos/used_edge` (epibtx_tick.hpp:79-81). Flattening *those* to a single
  `vector` indexed `pos*time_slots_+slot` removes a pointer-chase per slot in the
  `get_used`/`add_path`/`remove_path` hot loops — directly relevant because param-wait
  grows `time_slots_`. *med impact, med effort, med risk.* Flag
  `LORR_EPIBTX_TICK_FLATTEN_RESERVATION`.
- **Lazy `recompute_objective_unbiased`** (rank 10). `EPIBTX_LNS::solve` calls it
  (epibtx_lns.cpp:316-317) → `init_smart_dist_dp()` full rebuild (epibtx_score.cpp:657-659,
  epibtx.cpp:1235). Flagship-perf, not tick-specific; verify it actually changes
  `numTaskFinished` before investing (objective-quality has historically been a weak lever
  per project memory). *med impact, low effort, med risk.* Flag
  `LORR_EPIBTX_LNS_LAZY_OBJECTIVE_RECOMPUTE`.
- **Preallocate per-op path buffers** (raw L4 #3): micro-opt on
  `init_smart_dist_dp`/`compute_op_paths` (epibtx.cpp:1267-1280). Low impact, low effort,
  low risk. Flag `LORR_EPIBTX_PREALLOC_PATHS`. Nice-to-have, not a throughput lever.
- **Region-shuffle / batched LNS sweeps** (raw L4 #4): targets large-instance shuffle cost
  (epibtx_lns.cpp:357-361). Out of scope for the dense group (small maps); park for
  fulfill/iron. *med impact, med effort.*
- **Early-exit multi-conflict / fast-path strict depths** (raw L4 #5,#6): micro-opts on
  the flagship `get_used`/collide paths. The `answer==-2` short-circuit already exists in
  both iterators (epibtx_tick.cpp:204,215; epibtx.cpp:386-410); marginal further gain.
  Low priority.

---

## Full findings — every surviving idea (code_refs verified)

### Param-wait core (L2) — KEEP, this is the hypothesis

- **Shift-aware tick enumeration `base += cumulative_wait`** — epibtx_tick.cpp:140-182.
  Sound and verified: geometry is reused, only `base` shifts. correctness_note: trailing
  W(k) must not shift; hand-trace 2-robot tunnel with waits at different positions.
- **W(k) journaling-table enumeration** — epibtx_tick.cpp:323 (build_impl loop),
  551-586 (robot_desires build). Cleanest as a `vector<WaitParam>` lookup, not arithmetic
  re-encoding. correctness_note: prune `k > remaining ticks`; empty table at `wait_cap=0`.
- **Reuse get_used/add_path/remove_path** — epibtx_tick.cpp:201,260,287. CORRECTED:
  lambda bodies unchanged, but `for_each_reservation` signature + 3 call sites change to
  pass wait params (raw "ZERO changes" claim was inaccurate; the iterator reads only
  `desired` and a static op pool, operations_map.hpp:23,25).
- **Param-wait as MODE in EPIBTX_TICK, no fork** — epibtx_tick.hpp:41-169. KEEP; matches
  spec "не плодить дубликат, расширять".
- **EPIBTX3_LNS = inherit EPIBTX_TICK** — epibtx_tick_lns.hpp:18, epibtx_tick_lns.cpp:41.
  CORRECTED: `EPIBTX_TICK_LNS` **already exists** and already inherits `EPIBTX_TICK`; it
  inherits param-wait for free. The "create new class ~100 lines" framing is obsolete.

### Bugs (L3) — KEEP all, see "Bugs to fix first"
- time_slots_ undersizing (epibtx_tick.cpp:411) — verified, mirror at epibtx.cpp:116-119.
- used_pos/used_edge sizing (epibtx_tick.cpp:414-416, ASSERTs 268/270,295/297) — verified.
- silent truncation (epibtx_tick.cpp:145-148) — verified, mirror epibtx.cpp:116-119.
- skipped_init_ partial reservation (epibtx_tick.cpp:420-448, 427-431) — verified.
- mid-primitive restoration asymmetry (epibtx_tick.cpp:336-361,572-584) — verified, depends
  on bugs 1–3.
- degenerate FORWARD boundary edge (epibtx_tick.cpp:157-172) — verified, depends on sizing.

### Algo (L1) — partial keep
- **chain_dead_end_strict A/B on tunnel** — epibtx_build.cpp:259-296, flag
  epibtx_internal.hpp:178. KEEP as a cheap tunnel-targeted toggle. CORRECTED: it's a
  binary env flag, not mode=1/2. Note this is the **flagship EPIBTX/EPIBTX_LNS** path; for
  EPIBTX3 (which is `EPIBTX_TICK`-based) the analogous multi-conflict-skip logic lives in
  `build_impl` (epibtx_tick.cpp:331-333) and has no such strict-scan yet — porting it is a
  separate (medium) idea.
- **Reorder candidates / early-progress gate** — epibtx.cpp:1313-1335 (init_robot_desires
  reverse+stable_sort verified), epibtx_build.cpp:184-206. KEEP as low-effort enumeration
  tweak; medium risk (may starve lateral/sidestep moves in tunnel — needs fallback).
- **LNS revisit reset per sweep** — epibtx_lns.cpp:206-211 (revisit_limit). Largely
  **already implemented** as `LORR_EPIBTX_LNS_RAND_REVISIT` (epibtx_lns.cpp:59-75,300-301);
  the idea reduces to A/B-tuning the existing knob, not new code. EPIBTX_LNS only — would
  need mirroring into `EPIBTX_TICK_LNS` for EPIBTX3_LNS.
- **Seed sparse-reserve / seed fast-path / candidate-limit** — epibtx.cpp:945-1030,
  1098-1122; epibtx.hpp:438-440, epibtx_build.cpp:184-453. PARK: high-risk
  (re-introduces sweep collisions) or high-effort with speculative payoff; the seed-
  fast-path is a pre-check that duplicates existing `get_used` work for marginal gain.

### Perf (L4) — see "Perf backlog"
- Flatten reservation (epibtx.hpp:157-160 = already flat Matrix; real target is
  epibtx_tick.hpp:79-81 jagged) — CORRECTED target.
- Lazy objective recompute (epibtx_lns.cpp:313-318, epibtx_score.cpp:657-661,
  epibtx.cpp:1235) — verified, flagship-perf.
- Prealloc paths (epibtx.cpp:1267-1280) — verified, micro.
- Region shuffle (epibtx_lns.cpp:350-370) — verified, large-map only (out of dense scope).
- Early-exit multi-conflict / fast-path depths (epibtx.cpp:382-481, 432-479) — verified,
  short-circuit already present, marginal.

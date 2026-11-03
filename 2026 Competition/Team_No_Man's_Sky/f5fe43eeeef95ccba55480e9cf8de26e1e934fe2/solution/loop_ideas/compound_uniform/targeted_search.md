# LENS B — targeted search that COMPOUNDS with uniform-power RANDOM-ONLY

Foundation (verified, do not re-derive): `LORR_EPIBTX_OBJ_UNIFORM_POWER=1` +
`_RANDOM_ONLY=1` flattens `robot_power[r]` to 1.0 for all active agents on RANDOM
maps (`epibtx.cpp:759-765`). This makes sacrificial unblock moves (a near-goal
agent waits so ≥2 tail agents pass) score NET-POSITIVE in `cur_score` (was
NEGATIVE under exp3 because tail power ≈ 0.001). EVAL rand-A +6.3% robust (4/4).
But `consider()` only accepts what the sweep FINDS — and the LNS sweep
(`epibtx_lns.cpp:322-370`) rebuilds agents in a SHUFFLED order via
`call_epibtx`, with each `try_build(r)` (`epibtx_lns.cpp:268-278`) doing
`remove_path(r)` then the recursive push-chain `try_build(r, counter)`. Random
spatial cluster-destroy was within-noise (planning-15) because it does not
concentrate rebuilds where the unlocked sacrificial move pays off.

## Verified data structures available to the sweep (all `protected` in EPIBTX, LNS subclass reads them)
- `robots[r].priority` = `get_hm().get(node, target)` summed over remaining
  waypoints (`bridge_state_convert.cpp:213-223`). **HIGH value = FAR from goal =
  TAIL; LOW value = NEAR goal.** Verified — this is the entire basis of the win.
- `robots[r].target` (cell+1), `robots[r].node`, `get_hm().get(node, target)` =
  exact distance-to-goal. `robots[r].is_disable()`.
- `pos_to_robot_[cell]` (`epibtx.hpp:154`, filled `epibtx.cpp:1258-1264`) =
  agent **physically standing** on `cell` right now, or `-1`. STATIC pre-solve
  snapshot, constant across the whole solve+LNS. This is the "who blocks cell X".
- `op_poses_path(r, op)` (`epibtx.cpp:59-65`) = `Path` of cells op traverses;
  `robot_desires[r][0]` = best-progress op for r (sorted smart_dist-asc,
  `epibtx.cpp:1333-1336`). So "where tail r WANTS to go" = cells of
  `op_poses_path(r, robot_desires[r][0])`.
- `get_used(r)` (`epibtx.cpp:382-481`) = current blocker of `desires[r]`: `-1`
  free, a robot id (single blocker), `-2` (≥2 blockers). Live during sweep.
- `order` (rebuilt each sweep by shuffle) — the rebuild order `call_epibtx`
  iterates. `consec_wait_per_agent` via `epibtx_deadlock_state()`
  (`epibtx_internal.hpp:446`) = per-agent consecutive-WAIT count (cross-tick).
- `get_map_type()` (`info.cpp:384`) for the `_RANDOM_ONLY` gate.

---

## IDEA 1 — BLOCKER-FIRST sweep order (`LORR_EPIBTX_LNS_BLOCKER_FIRST_RANDOM_ONLY`)

**File:line anchor:** `epibtx_lns.cpp:322-360` (the `call_epibtx` lambda + the
`std::shuffle(order...)` at 357-359 inside the `while` loop in `solve()`).

**Mechanism (exact, traced):** In the sweep loop, after the existing shuffle,
when the flag is ON and `get_map_type()==RANDOM`, build a **front segment** of
`order` consisting of near-goal agents that physically sit on some tail agent's
best path, immediately followed by those blocked tails — then the rest in the
already-shuffled order. Detection, all from verified structures:

```
// inside solve(), gate computed once: blocker_first = cfg && get_map_type()==RANDOM
// after std::shuffle(order...) (epibtx_lns.cpp:357-359), before call_epibtx():
if (blocker_first) {
    // 1. pair (blocker near-goal agent, blocked tail) detection.
    //    tail = high priority value; its desired path = op_poses_path(tail, robot_desires[tail][0]).
    //    if a cell on that path is occupied (pos_to_robot_) by a LOWER-priority
    //    (nearer-goal) agent => that agent is a blocker, tail is blocked.
    front.clear(); in_front.assign(n,false);   // reused scratch members
    for (uint32_t tail : order) {
        if (robots[tail].is_disable() || robot_desires[tail].empty()) continue;
        const uint32_t my_pri = robots[tail].priority;
        const auto &poses = op_poses_path(tail, robot_desires[tail][0]);
        for (uint32_t c = 0; c < poses.size(); c++) {
            const uint32_t cell = poses[c];
            if (cell == 0 || cell >= pos_to_robot_.size()) continue;
            const uint32_t occ = pos_to_robot_[cell];
            if (occ == uint32_t(-1) || occ == tail) continue;
            if (robots[occ].priority < my_pri) {           // occ is nearer goal => the blocker
                if (!in_front[occ])  { front.push_back(occ);  in_front[occ]=true; }
                if (!in_front[tail]) { front.push_back(tail); in_front[tail]=true; }
                break;                                      // one blocker is enough to flag tail
            }
        }
    }
    // 2. stable-partition order: front-segment first (preserving discovery order),
    //    then the rest in shuffled order.
    if (!front.empty()) {
        std::stable_partition(order.begin(), order.end(),
                              [&](uint32_t r){ return in_front[r]; });
        // (front discovered order ≈ stable_partition order; exact ordering not load-bearing)
    }
}
call_epibtx();
```
Add `std::vector<uint32_t> front_scratch_;` and `std::vector<uint8_t> in_front_scratch_;`
as members (reused, no per-sweep alloc after first). Flag in config.hpp/cpp as
`obj`-sibling bool `lns_blocker_first_random_only` (env
`LORR_EPIBTX_LNS_BLOCKER_FIRST_RANDOM_ONLY`), default false.

**Why it COMPOUNDS with uniform-RO (not redundant with random-spatial destroy):**
Random-spatial cluster-destroy rebuilds a geometric blob — most of which is NOT
a blocker/blocked-tail pair, so the rare sacrificial opportunity is diluted and
lost in noise. This orders the sweep so the near-goal blocker is rebuilt FIRST
(it can now choose a WAIT/side-step op because under uniform power that op is no
longer score-negative — the flatten is the enabler), and its blocked tail is
rebuilt IMMEDIATELY AFTER, while the blocker's concession is fresh, so the tail's
`try_build` finds the just-freed cell via `get_used` returning `-1`. Without
uniform-RO this ordering does nothing (blocker's concession is still
score-negative → `consider()` rejects it). The pairing is exactly the structure
the win unlocked but the shuffle scatters.

**Predicted magnitude + map:** RANDOM only (gated). rand-A/B (open, eval map)
**+1.5–4%** on top of uniform-RO; concentrates the already-won sacrificial moves
so it should also **reduce rand-C dispersion** (the noisy 900ms clone) because
the productive rebuild is found deterministically early rather than
shuffle-dependent late. dense maze/room/tight: byte-identical (gate). Neutral-to-
small on rand if few blocker pairs exist (degrades to plain shuffle).

**Risk + edge cases:** (a) `op_poses_path` for `robot_desires[tail][0]` is the
BEST op, not the committed `desires[tail]` — that is intentional (we want where
the tail wants to go, the lock victim). (b) `front` can in pathological dense-rand
become most of `order` → sweep front degenerates to "near-goal first" which is
the priority order anyway (harmless, that is the seed order). (c) `pos_to_robot_`
only has the FRONT cell per agent (one agent per cell), so a tail blocked by an
agent that is itself mid-op is still detected by physical position — correct,
since physical occupant is what blocks `get_used`. (d) Cost: O(N · op_len) per
sweep = same order as one `call_epibtx` pass; cheap. (e) reversibility: flag off
→ `blocker_first=false` → the `if` body never runs → byte-identical
(`std::shuffle` path unchanged).

**Confidence:** 6/10. Mechanism is verified end-to-end and the compounding logic
is sound; magnitude uncertain (could be within-noise if the shuffle already hits
these pairs often enough across many sweeps within budget).

---

## IDEA 2 — BLOCKER-DESTROY: when a tail is blocked, force-rebuild its blocker first inside the push-chain (`LORR_EPIBTX_LNS_BLOCKER_DESTROY_RANDOM_ONLY`)

**File:line anchor:** `epibtx_lns.cpp:268-278` (`try_build(uint32_t r)` — the
per-agent root that the sweep calls) and `epibtx_lns.cpp:159-266` (the recursive
`try_build(r, counter)`).

**Mechanism (exact, traced):** Idea 1 reorders WHICH agent the sweep visits;
this is a stronger, targeted *destroy* primitive at the root of a single rebuild.
In `try_build(uint32_t r)` (the root), when ON + RANDOM + `r` is a **blocked
tail** (its best op `robot_desires[r][0]` is currently occupied by a nearer-goal
agent `b` per `pos_to_robot_`), FIRST temporarily remove the blocker `b`'s path,
try to rebuild `b` into a conceding op, then rebuild `r`; accept the joint move
iff `consider()` holds; else roll both back. Concretely this is a 2-agent
transactional destroy keyed on the blocker, NOT a random blob:

```
void EPIBTX_LNS::try_build(uint32_t r) {
    old_score = cur_score;
    if (blocker_destroy_active_ /* cfg && get_map_type()==RANDOM */) {
        const uint32_t b = find_blocking_neighbor(r);   // nearer-goal occupant of robot_desires[r][0] path, or -1
        if (b != uint32_t(-1) && !(b < skipped_init_.size() && skipped_init_[b])) {
            const double score_ckpt = cur_score;
            const uint32_t r_desire0 = desires[r], b_desire0 = desires[b];
            remove_path(r); remove_path(b);
            visited_counter++;                              // fresh visited window for this micro-destroy
            uint32_t counter = 0;
            // rebuild blocker first (it can now concede: uniform power makes its WAIT/side-step non-negative)
            const bool b_ok = (try_build(b, counter) == RetType::ACCEPTED);
            counter = 0;
            const bool r_ok = (try_build(r, counter) == RetType::ACCEPTED);
            if (r_ok && consider()) { return; }            // joint move kept
            // rollback: restore both to pre-destroy desires + reservations
            if (r_ok) remove_path(r);
            if (b_ok) remove_path(b);
            desires[r] = r_desire0; add_path(r);
            desires[b] = b_desire0; add_path(b);
            cur_score = score_ckpt;
            return;
        }
    }
    // ... existing baseline body unchanged (remove_path(r); try_build(r,counter); ...) ...
}
```
`find_blocking_neighbor(r)` = the inner loop from Idea 1 (first nearer-goal
`pos_to_robot_` occupant on `op_poses_path(r, robot_desires[r][0])`). Members
reused. Flag `lns_blocker_destroy_random_only` (env
`LORR_EPIBTX_LNS_BLOCKER_DESTROY_RANDOM_ONLY`), default false.

**Why it COMPOUNDS with uniform-RO and differs from random-spatial destroy:**
random-spatial destroy picks the *neighborhood* by geometry and rebuilds it in
default order — the blocker is not guaranteed to be rebuilt before the tail, and
even if it is, the blob includes many irrelevant agents that re-take the freed
cell. THIS destroy is *semantically targeted*: it removes EXACTLY the
blocker+tail pair and rebuilds the blocker first so the conceding op (now
score-OK under uniform power) is taken, then the tail steps into the vacated
cell. The destroy is the FIND mechanism for the move the flatten made acceptable.
Under exp3 the blocker's concession is score-negative → `consider()` (line 156)
rejects the joint move → no-op → exactly why this only pays under uniform-RO.

**Predicted magnitude + map:** RANDOM only. Potentially the **largest** of the
three because it both targets AND guarantees rebuild order: rand-A/B
**+2–5%** over uniform-RO; should firm dense-total by removing the
shuffle-luck dependence on rand-C. Tight maze/room/dense: byte-identical (gate).

**Risk + edge cases:** (a) **Recursion/visited bookkeeping is the real risk** —
the nested `try_build(b,...)` then `try_build(r,...)` reuse `visited`/`curr_visited`/
`visited_num`; I bump `visited_counter` once for the micro-destroy so the
revisit-limit logic (lines 206-213) is consistent, but this must be validated
that it cannot leave a path double-removed/double-added. The rollback path
mirrors the baseline `try_build` rollback (lines 225-229, 276-277) so ownership
ASSERTs (315/317/321/323) should hold; **needs a compile + smoke to confirm no
ASSERT trip**. (b) Must skip `skipped_init_[b]` (partial reservation → remove_path
ASSERT 321), handled. (c) If `b` rebuild fails, the tail rebuild may still
succeed alone (degrades to baseline single rebuild). (d) Cost: each blocked-tail
root does up to ~2× the work of a normal rebuild; bounded by budget
(`get_now() >= end_time` check at line 160). (e) reversibility: flag off →
`blocker_destroy_active_=false` → baseline body runs unchanged → byte-identical.

**Confidence:** 5/10. Highest upside but highest implementation risk
(transactional 2-agent destroy with shared visited state). The score-rollback is
the fragile part — `cur_score` is restored explicitly, but
`add_path`/`remove_path` also mutate `cur_score` via `update_score`, so the
explicit `cur_score = score_ckpt` after the symmetric add/remove must be verified
to land byte-exact (it should: telescoping add/remove cancels, then restore is a
belt-and-suspenders that could itself desync if counts are off — recommend
ASSERT-checking in a debug run).

---

## IDEA 3 — STUCK-TAIL re-seed before sweep: reset zero-progress tail agents to their best op (`LORR_EPIBTX_LNS_STUCK_RESEED_RANDOM_ONLY`)

**File:line anchor:** `epibtx_lns.cpp:297-320` (`solve()`, between
`EPIBTX::solve()` at 302 and the sweep `while` at 350) — a one-shot re-seed pass.

**Mechanism (exact, traced):** After the baseline `EPIBTX::solve()` produced the
incumbent, but before the LNS sweep, when ON + RANDOM: for each tail agent
(high priority value) whose committed `desires[r]` makes **zero progress**
(`get_smart_dist(r, desires[r]) >= get_smart_dist(r, 0)`, i.e. its move is no
better than WWW — it is parked/stuck), try to rebuild it into its best op via the
existing `try_build(r)` so the sweep starts from a state where stuck tails have
already attempted to move:

```
// in solve(), after EPIBTX::solve()/recompute_objective_unbiased(), before lns_sweeps_=0:
if (stuck_reseed_active_ /* cfg && get_map_type()==RANDOM */) {
    visited_counter++;
    for (const uint32_t r : order) {                    // order = priority asc; iterate, pick tails
        if (get_now() >= end_time) break;
        if (r < skipped_init_.size() && skipped_init_[r]) continue;
        if (robots[r].is_disable() || robot_desires[r].empty()) continue;
        // stuck = committed op makes no progress vs staying put
        if (get_smart_dist(r, desires[r]) < get_smart_dist(r, 0)) continue;  // already progressing
        if (visited[r] == visited_counter) continue;
        try_build(r);   // existing root: remove + push-chain + consider-gated accept
    }
}
```
Flag `lns_stuck_reseed_random_only` (env `LORR_EPIBTX_LNS_STUCK_RESEED_RANDOM_ONLY`),
default false. Note `get_smart_dist(r,0)` is op-0 = WWW; the diff is exactly the
per-agent term in `update_score` (line 664), so "no progress" = that term ≤ 0.

**Why it COMPOUNDS with uniform-RO:** Under exp3 a stuck tail (power ≈ 0.001)
contributes almost nothing to `cur_score`, so the baseline `EPIBTX::solve()`
leaves it parked and the sweep rarely revisits it productively (its rebuild can't
clear the consider-gate because freeing it requires a near-goal agent to concede
— score-negative under exp3). Under uniform-RO each tail's progress is worth a
full unit, so a stuck tail's rebuild (which may trigger a push-chain that makes a
near-goal agent concede) is now `consider()`-acceptable. This pass directs budget
at exactly the stuck tails the flatten just made worth unparking, as a warm
front-load before the shuffled sweeps. It is the cheapest of the three (one extra
partial pass, reuses `try_build`).

**Predicted magnitude + map:** RANDOM only. **+1–2.5%** over uniform-RO on
rand-A/B; modest but cheap and low-risk. Mild dense-total firming. Tight maps:
byte-identical (gate). Could be **within-noise** if the first shuffled sweep
already revisits these tails quickly — that is the main downside risk.

**Risk + edge cases:** (a) Lowest risk — it only calls the EXISTING `try_build(r)`
root (already proven correct in the sweep), just with a targeted selection set
and one `visited_counter` bump. No new transactional logic. (b) `try_build`
already guards `skipped_init_` via the caller pattern (lines 331-333 mirror);
replicated. (c) Spends a slice of budget before the sweep — on tiny budgets this
could steal a sweep; bounded by the `get_now() >= end_time` check. (d) Must use
`desires[r]` (committed) for the stuck test, not `robot_desires[r][0]` — verified
that `desires[r]` is the post-`EPIBTX::solve()` committed op. (e) reversibility:
flag off → pass skipped → byte-identical.

**Confidence:** 6/10. Mechanism verified, lowest implementation risk, but
smallest and most likely to be partially redundant with the shuffled sweeps that
follow (they also revisit tails). Good "safe firming" candidate, weaker headline.

---

## Dropped while reading the code (honest)
- **"Re-seed via destroy of the whole stuck cluster"** — that is random-spatial
  destroy under another name (planning-15, within-noise). Idea 3 differs by being
  a *selection* (stuck tails) re-run of the proven `try_build`, not a geometric
  blob destroy + rebuild.
- **Priority-gate variant inside the targeted destroy** — DEAD per constraints
  (`lns_priority_gate` is a no-op in sweeps; the gate at line 211 only fires under
  `LORR_LNS_PRIORITY_GATE`). I deliberately do NOT route the new destroys through
  it.
- **Detecting blockers via `get_used(r)`==single-id instead of `pos_to_robot_`** —
  considered, but `get_used` returns the owner of a RESERVATION slot (depth-indexed,
  could be a future-step owner), whereas `pos_to_robot_` is the physical current
  occupant = the true "agent sitting in the tail's way". For the sacrificial-lock
  the physical occupant is the right target, so I use `pos_to_robot_`. (`get_used`
  is still used inside `try_build`'s push-chain as before — untouched.)

---

## TERSE SUMMARY (one line per surviving idea)
- IDEA 1 — BLOCKER-FIRST sweep order — `epibtx_lns.cpp:322-360` — rand-A/B +1.5–4% over uniform-RO + reduces rand-C dispersion — confidence 6/10
- IDEA 2 — BLOCKER-DESTROY (force-rebuild blocker before tail in a 2-agent transaction) — `epibtx_lns.cpp:268-278` — rand-A/B +2–5% over uniform-RO (largest upside) — confidence 5/10
- IDEA 3 — STUCK-TAIL re-seed before sweep — `epibtx_lns.cpp:297-320` — rand-A/B +1–2.5% over uniform-RO (cheapest, lowest risk) — confidence 6/10

# SYNTHESIS / ADVERSARIAL REVIEW — compound-with-uniform-RO

Reviewer verified every idea against the ACTUAL code bodies (not lens text, not comments).
Scope guard: all candidates are PLANNER-INTERNAL (`src/planner/epibtx*`, `config.*`), default-off,
flagship byte-identical when off, effect gated to `MapType::RANDOM` via `get_map_type()`.

## Verified ground-truth (the facts that decide the ranking)

1. **`robot_power[]` enters the objective at exactly one site** — `update_score`
   (`epibtx_score.cpp:664-665`): `diff = get_smart_dist(r,0) - get_smart_dist(r,desired)`,
   `cur_score += sign*diff*robot_power[r]`. Confirmed. Under uniform-RO every active
   `robot_power[r]==1` (`epibtx.cpp:762-764`), so `cur_score = Σ diff` = flat cells-of-progress.

2. **`consider()`** (`epibtx_lns.cpp:152-157`): `old_score - anneal_tol_ - 1e-6 <= cur_score`.
   Default `anneal_tol_=0` → strict hill-climb. This is the gate that vetoes sacrificial moves
   under exp3 and accepts them under flat.

3. **The anneal machinery is FULLY IMPLEMENTED and proven safe** — `solve()` lines 341-398:
   - `saved_anneal_tol = lns_anneal_tol()` (env-only static, line 341), `best_incumbent` auto-on
     when tol>0 (line 342).
   - loop `while (!skip_loop && get_now() < end_time)` (line 350) — **exits ONLY at deadline**;
     `strict_converged` does NOT break, it only flips `anneal_tol_` (line 356).
   - strict phase until a sweep fails to improve (line 366) → then `anneal_tol_=saved_anneal_tol`
     for all remaining sweeps.
   - best snapshot (362-365) + two-phase restore (380-396) → returned `cur_score >= best_score`
     which is `>= the strict-phase optimum`. **No-regression is structurally guaranteed.**
   - It is **env-only and NOT map-gated.** No RANDOM-only path exists today.

4. **The LNS runs sweeps until the planner deadline and plateaus LONG before it.**
   `lns_sweeps_avg≈598` on rand-A (`02_results.md`). A small open map hill-climbs to plateau in
   tens of sweeps, so the vast majority of those ~598 sweeps re-derive the same plateau (the
   shuffle gives only weak diversity). That wasted tail is the fuel the anneal phase consumes.
   NB: the `solve_budget_remaining_us_min=76139` figure in `02_results.md` is the **SCHEDULER's**
   DpScheduler budget (`scheduler_dispatch.cpp:371`), NOT the planner's — lens C mis-attributed
   it. The correct planner signal is `lns_sweeps_avg` + the deadline-bound loop, which still
   supports "plateau with budget left." Claim survives on the right evidence.

5. **`recompute_order_and_power` runs BEFORE `pos_to_robot_` is built.** In `clear()`:
   `recompute_order_and_power()` (epibtx.cpp:1465) → `init_smart_dist_dp()` (1469, builds
   `pos_to_robot_` at 1258). So a power-shape keyed on the blocker graph at recompute-time is
   impossible; `consec_wait_per_agent` is the only cheap blocker-ish proxy there. Confirmed.
   By the time the LNS sweep runs, `pos_to_robot_` IS populated and CONSTANT through the solve
   (static physical-occupant snapshot) → blocker-targeting ideas in the sweep are feasible.

6. **`pos_to_robot_` is a static physical-occupant snapshot, NOT the live reservation.**
   `get_used(r)` (epibtx.cpp:382-) reads `used_pos/used_edge` (live reservation tables), which DO
   update as the push-chain removes/adds paths. `pos_to_robot_` does not. So blocker-first /
   blocker-destroy detect the *initial physical* blocker (correct target for the physical
   sacrificial-lock) but cannot see a cell freed earlier in the same sweep via `pos_to_robot_`.

7. **Portfolio selection is argmax over per-instance `get_score()`** (`pepibtx_lns.cpp:113-121`)
   — the one-step `cur_score`. Under exp3 this is a gameable, non-throughput proxy (ideas.md
   planner-search lens). **Under uniform-RO `cur_score = Σ diff` = total progress = a throughput-
   ALIGNED objective.** Therefore any lever that raises a per-instance flat `cur_score` (anneal,
   targeted destroy) composes correctly with the argmax — it selects the genuinely-more-progress
   instance. This is a strong, often-missed reason the flatten makes search levers pay.

8. **History check (decisive for "is it really untested on top of flatten"):**
   `readme/ideas.md:435` (planner-search lens "ALREADY TRIED & REJECTED") lists *threshold-accept/
   anneal, blocked-first order, worst-first destroy, LNS pre-passes, uniform power*. BUT every one
   of those was tested under the OLD exp3 objective (the same list rejects "uniform power" — which
   is exactly the win, now resurrected by the RANDOM-only gate). `readme/ideas.md:280` explicitly
   says the plateau regime for anneal was **"untested"**. `grep` of `loop_ideas/` finds NO history
   of anneal / blocker-first / worst-first ever run *on top of* uniform-RO. So all three lenses'
   "compound" framing is legitimate: the flatten is what turns the consider()-veto OFF, which is
   the precondition none of those rejections had.

---

## WINNER — C1: RANDOM-only threshold-accepting (`lns_anneal_tol` + `_random_only` gate)

Anchor: `epibtx_lns.cpp:341-342` (the two env reads) + new config fields after `obj_power_floor`
(config.hpp:942 struct / config.hpp:2044 defaults) + env parse beside config.cpp:388.

**Why it wins the ranking:**
- **Genuinely compounds (mechanism, not hope).** Under flat power on rand, the strict-phase
  plateau is bordered by sacrificial moves whose `Σ diff` dips slightly negative for one step then
  goes strongly positive once the freed tails advance in the next sweeps. `anneal_tol≈1–3` lets
  `consider()` cross that one-step dip; the following sweeps capture the multi-agent gain.
  Under exp3 the same plateau is a coordination optimum where annealing just thrashes high-power
  agents (why global anneal was rejected) — the flatten is the precondition that makes the escape
  *worth* crossing. Two multiplicative levers: flatten = "escape is worth it", anneal = "escape is
  reachable".
- **Firms dense-total (the second half of the ask).** The rand-C dispersion comes from the
  shuffle landing in different plateaus run-to-run with the post-plateau sweeps wasted. Anneal
  spends those wasted sweeps consistently crossing toward the better basin, and best-incumbent
  restore floors every run at `>= strict optimum` → it should lift the −5.9% rand-C outlier toward
  the others while keeping the robust rand-A gain. This is the most direct dispersion lever of all
  candidates.
- **Composes with the argmax selection** (fact 7): higher flat `cur_score` = more progress, so the
  portfolio picks the annealed instance for the right reason.
- **Cheapest + lowest risk by a wide margin.** ~10 lines; the algorithm already exists and its
  no-regression property is structurally proven (fact 3). No new transactional/rollback logic
  (unlike blocker-destroy), no new per-sweep detection pass (unlike blocker-first).
- **Reversible/default-off:** config default `lns_anneal_tol=0.0` → `cfg_anneal_eff=0` →
  `saved_anneal_tol=max(env, 0)`; if the legacy env is also unset → strict hill-climb → byte-id.

**Adversarial concerns examined and cleared:**
- *"anneal already rejected" (ideas.md:435)* — under exp3 only; plateau regime explicitly
  untested (ideas.md:280); never tested on top of flatten. Resolved.
- *"never reaches anneal phase"* — loop is deadline-bound and plateaus tens-of-sweeps in while
  doing ~598 sweeps → anneal phase active for the long wasted tail. Resolved.
- *"could regress dense-total"* — best-incumbent restore guarantees `>= strict optimum`;
  random-only gate keeps maze/room/fulfill/iron byte-identical. Worst case = wasted budget, never
  a worse plan. Resolved.
- *env collision* — keep legacy static `LORR_LNS_ANNEAL_TOL` (`lns_anneal_tol()`) alive as a debug
  knob; add a separate config-backed `LORR_EPIBTX_LNS_ANNEAL_TOL_CFG` so the two don't fight, and
  combine with `std::max(lns_anneal_tol(), cfg_anneal_eff)`.

**Implementation spec (a coder can execute directly):**
1. `config.hpp` epibtx struct, immediately after `double obj_power_floor;` (line 942):
   ```cpp
   double   lns_anneal_tol;
   bool     lns_anneal_tol_random_only;
   ```
2. `config.hpp` defaults block, immediately after `.obj_power_floor = 0.0,` (line 2044):
   ```cpp
   .lns_anneal_tol             = 0.0,
   .lns_anneal_tol_random_only = true,
   ```
   (random_only default `true` is safe because the EFFECT is gated by `lns_anneal_tol>0`, which is
   off by default — so this is still byte-identical until someone sets the tol.)
3. `config.cpp` env parse, beside line 388 (`obj_power_floor`):
   ```cpp
   cfg.planner.epibtx.lns_anneal_tol =
       parse_nonneg_double_env("LORR_EPIBTX_LNS_ANNEAL_TOL_CFG", cfg.planner.epibtx.lns_anneal_tol);
   cfg.planner.epibtx.lns_anneal_tol_random_only =
       parse_bool_env("LORR_EPIBTX_LNS_ANNEAL_TOL_RANDOM_ONLY", cfg.planner.epibtx.lns_anneal_tol_random_only);
   ```
4. `epibtx_lns.cpp` `solve()`, REPLACE lines 341-342:
   ```cpp
   const double cfg_anneal = get_config().planner.epibtx.lns_anneal_tol;
   const bool   anneal_ro  = get_config().planner.epibtx.lns_anneal_tol_random_only;
   const double cfg_anneal_eff =
       (cfg_anneal > 0.0 && (!anneal_ro || get_map_type() == MapType::RANDOM)) ? cfg_anneal : 0.0;
   const double saved_anneal_tol = std::max(lns_anneal_tol(), cfg_anneal_eff);
   const bool best_incumbent = lns_best_incumbent() || saved_anneal_tol > 0.0;
   ```
   Everything downstream (343-398) is unchanged and already correct. `get_map_type()` is O(1)
   (static ref, `info.cpp:384`) and `info.hpp` is already included (`epibtx_lns.cpp:3`).

**Test:** within-run A/B on rand-A/B/C/D, 10k, p64×t1, SYNC_STEP, with
`LORR_EPIBTX_OBJ_UNIFORM_POWER=1 LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1` ALWAYS ON, sweeping
`LORR_EPIBTX_LNS_ANNEAL_TOL_CFG ∈ {0(=uniform-RO baseline), 1, 2, 4}`. Read per-rand-scenario
finished; success = rand-A mean ≥ uniform-RO AND rand-C spread tighter (the dispersion fix). Large
maps byte-identical (gate) — one smoke to confirm.

Predicted: rand (incl. rand-A) +1.5–4% on top of uniform-RO, strongest dispersion-tightening on
rand-C. Confidence 7/10.

---

## RUNNERS-UP

### R1 — IDEA 1 / A2-flavored: BLOCKER-FIRST sweep order (`epibtx_lns.cpp:322-360`)
Reorder `order` after the shuffle so a near-goal physical blocker (via `pos_to_robot_`) and its
blocked tail are rebuilt consecutively. Verified feasible: `pos_to_robot_` const through solve
(fact 6), `op_poses_path`/`robot_desires` available, O(N·op_len)/sweep cheap, off → byte-identical.
**Why not first:** it changes WHICH moves the sweep FINDS, but the sweep already does ~598 shuffled
passes — it gets many chances at these pairs, so the marginal gain over uniform-RO risks landing
within-noise (the lens itself rates magnitude uncertain). C1 changes the ACCEPTANCE rule, which is
strictly additive to the find-rate and free (machinery exists). Good SECOND experiment if C1's
dispersion fix is incomplete. Confidence 6/10.

### R2 — A2: STUCK-PROXY SELECTIVE FLATTEN (`epibtx.cpp:758-792`, stuck signal at :808)
Flatten power→1.0 only for tails with `consec_wait_per_agent[r] >= thr`, keep exp3 gradient
elsewhere. Verified: `consec_wait_per_agent` is populated unconditionally and already read at
epibtx.cpp:808; `get_map_type()` available. This is an ALTERNATIVE to uniform-RO, not a stack
(uniform's early-return at :762 no-ops it when uniform is on) — so it competes WITH uniform-RO
rather than compounding on top. **Why not first:** it must beat plain uniform-RO head-to-head to be
worth anything, and the "less over-flatten → less rand-C churn" hypothesis is plausible but
unproven; it also changes the power-sort tie-break. C1 is additive on top of the *existing* win
rather than a replacement bet. Genuinely distinct from dead cluster-destroy (it reshapes objective
WEIGHTS of lock-victims, not a spatial neighborhood pick). Confidence 6/10 as a uniform-RO
alternative.

### R3 — IDEA 3: STUCK-TAIL re-seed before sweep (`epibtx_lns.cpp:~320`)
One pre-sweep pass calling the existing `try_build(r)` on tails whose committed op makes no
progress. Lowest implementation risk (reuses proven `try_build`), off → byte-identical.
**Why not first:** smallest predicted effect and most likely redundant with the shuffled sweeps
that immediately follow (they also revisit tails). A safe "firming" complement to C1, not a
headline. Confidence 5/10.

---

## VERIFIED DEAD / DROP (do not implement)

- **C2 literal "flattened seed ORDER"** — ALREADY PRESENT. Under uniform-power
  `recompute_order_and_power` SKIPS the power-sort (epibtx.cpp:794-798), leaving the pure-priority
  order, and `init_seed_desires` (epibtx.cpp:1104) iterates exactly that. No-op. (Lens C correctly
  dropped this; its replacement "seed desire-selection" C2 is a different, higher-risk idea — see
  below.)
- **C2 replacement (seed desire-selection yield-bias, epibtx.cpp:1104-1126)** — DROP as a lead.
  Pass-2 reservation invariants are delicate (`get_used` feasibility + skipped_init force-or-skip);
  predicted +0.5–2% is the smallest of all and mostly overwritten by ~598 sweeps. High risk / low
  reward. Not dead, but not worth the porting risk vs C1.
- **C3 perturbation RESTART / ILS kick (epibtx_lns.cpp:350-370)** — DROP as redundant. It consumes
  the SAME post-plateau slack as C1 (both target the wasted tail sweeps), so they are substitutes;
  C1 reaches the same goal with ~10 lines of existing machinery while C3 needs new kick + targeted
  blocker-selection + restore wiring. Ship C1 first; only revisit C3 if anneal under-delivers.
- **IDEA 2: BLOCKER-DESTROY (2-agent transactional, epibtx_lns.cpp:268-278)** — DEFER, do not lead.
  Highest upside but the transactional rollback shares `visited`/`curr_visited`/`cur_score` across
  nested `try_build(b)`+`try_build(r)`; the explicit `cur_score = score_ckpt` after symmetric
  add/remove is fragile (telescoping must land byte-exact, ownership ASSERTs 315/317/321/323 must
  hold). Needs a debug-ASSERT smoke before trust. Off → byte-identical, so it's a legitimate later
  experiment, but it is the wrong FIRST move given C1's near-zero risk.
- **A1: RANDOM-only robot_power_exponent override (epibtx.cpp:777-785)** — DROP as a lead. It's an
  ALTERNATIVE power-shape (no-op'd by uniform's early-return when uniform is on), so it does not
  compound on top of the win; the lens itself concedes it's "more a variance lever than an additive
  gain," likely landing BETWEEN flagship and uniform. If uniform-RO is the chosen ship, A1 doesn't
  add to it.
- **A3: RANDOM-only power_floor (epibtx.cpp:788-790)** — DROP. Existing `obj_power_floor` with a
  random-only gate; its useful regime is a narrow middle floor (0.3–0.5), and at the high end it
  collapses into uniform-RO (no gain), at the low end into flagship. Weakest novelty, overlaps the
  win. Quick fallback A/B at most, never a lead.
- **priority-gate inside the new destroys** — correctly avoided by all lenses (no-op in sweeps;
  the gate at line 211 only fires under `LORR_LNS_PRIORITY_GATE`).

---

## VERDICT

There IS one real compounding lever worth implementing: **C1, RANDOM-only threshold-accepting**.
It is the only candidate that is simultaneously (a) additive ON TOP of uniform-RO rather than a
competing alternative power-shape, (b) backed by already-implemented, no-regression-proven
machinery (≈10-line config+gate, not a new algorithm), (c) genuinely untested in this regime (the
prior anneal rejection was global-under-exp3; the plateau regime was flagged untested and never
run on top of the flatten), and (d) a direct attack on BOTH halves of the ask — it crosses the
one-step sacrificial dip the flatten made worth crossing (rand-A push) and consistently spends the
~598-sweep wasted tail to converge toward the better basin (rand-C dispersion / dense-total
firming), while the best-incumbent restore floors every run at no-regression. It also composes
with the portfolio argmax, which under flat power is throughput-aligned.

The blocker-targeting family (R1 blocker-first, R2 stuck-selective, R3 stuck-reseed) is plausible
but each either competes with rather than compounds on uniform-RO (R2), risks within-noise because
the shuffle already explores the same pairs (R1), or is too small (R3). They are the right SECOND
round if C1's dispersion fix proves partial. Blocker-destroy (IDEA 2) and ILS-restart (C3) are
real but carry rollback fragility / C1-substitution respectively and should not lead. The space is
NOT exhausted — C1 is a clean, high-EV, low-risk shot — but beyond C1 the remaining ideas are
incremental and noise-prone, so I would gate any further work on whether C1 actually moves rand-C.

# LENS C — Acceptance & Seed exploitation of the flatten on RANDOM

Goal: ideas that COMPOUND with `LORR_EPIBTX_OBJ_UNIFORM_POWER=1 + _RANDOM_ONLY=1` (already ON),
pushing rand (eval = rand-A) further, OR firm up dense-total robustness (kill rand-C dispersion).
All planner-internal (epibtx / epibtx_lns / config), default-off, byte-identical when off,
effect map-gated to `MapType::RANDOM` via `get_map_type()` (free fn, `environment/info.hpp:378`,
already included in epibtx_lns.cpp:3).

Code verified end-to-end against actual bodies (not comments). Key facts established:

- **Score model** (`epibtx_score.cpp:663-665` `update_score`): per-agent term =
  `diff * robot_power[r]`, `diff = smart_dist(r,0) − smart_dist(r,desired)`. Under uniform-power
  ALL active `robot_power[r]==1` (`epibtx.cpp:762-764`). So flattened `cur_score = Σ diff` =
  number-of-cells-of-progress summed flat over agents. Sacrificial unblock (near-goal agent
  waits diff=0 so ≥2 tail agents each gain diff>0) is now NET-POSITIVE under flat, NET-NEGATIVE
  under exp3 — this is the whole win.
- **`consider()`** (`epibtx_lns.cpp:152-157`): accepts iff `old_score − anneal_tol_ − 1e-6 <=
  cur_score`. `anneal_tol_` default 0 → strict hill-climb (byte-identical).
- **`anneal_tol_` + best-incumbent restore ARE fully implemented** (`epibtx_lns.cpp:341-398`),
  strict-phase-then-anneal-phase with snapshot restore that guarantees `score >= baseline`. BUT
  they are **env-only** (`lns_anneal_tol()` / `lns_best_incumbent()`, lines 97-107 / 32-35),
  **NOT config fields, NOT map-gated**. There is no RANDOM-only path today.
- **NOT budget-bound on rand** (verified: `loop_ideas/stats_diagnostics/02_results.md:39-40` —
  `solve_budget_remaining_us_min=76139 > 0`, no timeout; `lns_sweeps_avg≈598`). LNS does ~600
  sweeps then plateaus with **76 ms budget left wasted** per solve on rand-A. This is the slack
  the anneal phase is designed to consume.
- **Prior anneal verdict** (`readme/ideas.md:280,435`): threshold-accept was rejected GLOBALLY,
  but the revise note explicitly flags the ONE unprobed regime: *"SMALL maps where budget is not
  starved and LNS actually plateaus (rand-C / maze / room / rand plateau where pn>1 is real) —
  untested."* This was NEVER tested **on top of the uniform-power flatten**, which is precisely
  what turns the plateau into one full of escapable sacrificial moves. Genuinely novel compound.
- **Seed order is ALREADY flattened under uniform-power**: `recompute_order_and_power`
  (`epibtx.cpp:794-798`) SKIPS the `robot_power`-desc sort when uniform+target, leaving the
  pure-priority sort from lines 731-733. `init_seed_desires` iterates that `order`
  (`epibtx.cpp:1051,1104`). So "build seed in flattened-priority order" (the prompt's idea C2 as
  literally stated) is a **NO-OP — already present.** Dropped; replaced with a sharper variant
  below (seed *desire* selection, not seed *order*).

---

## IDEA C1 — RANDOM-only threshold-accepting (anneal_tol) to escape the flattened plateau  ★ primary

**Anchor:** `epibtx_lns.cpp:97-107` (`lns_anneal_tol`), `:152-157` (`consider`), `:341-398`
(strict→anneal phase + best-incumbent restore). New config field
`planner.epibtx.lns_anneal_tol` + `lns_anneal_tol_random_only` (config.hpp ~line 942 after
`obj_power_floor`; config.cpp env parse ~line 388; defaults block ~line 2044).

**Exact change (sketch):**

1. config.hpp, in the epibtx struct after `obj_power_floor`:
```cpp
    // LNS threshold-accepting: consider() accepts a rebuild that worsens cur_score
    // by <= lns_anneal_tol (after the strict phase plateaus); best-incumbent restore
    // guarantees final score >= baseline. 0 (default) = strict hill-climb (byte-id).
    // _random_only gates the EFFECT to MapType::RANDOM (compounds with uniform-power:
    // the flattened plateau is full of sacrificial escapes worth crossing on open rand,
    // but tight maze/room must NOT anneal — sacrificial is bad there).
    double   lns_anneal_tol;
    bool     lns_anneal_tol_random_only;
```
2. config.cpp defaults (~2044): `.lns_anneal_tol = 0.0, .lns_anneal_tol_random_only = true,`
3. config.cpp env (~388):
```cpp
    cfg.planner.epibtx.lns_anneal_tol             = parse_nonneg_double_env("LORR_EPIBTX_LNS_ANNEAL_TOL_CFG", cfg.planner.epibtx.lns_anneal_tol);
    cfg.planner.epibtx.lns_anneal_tol_random_only = parse_bool_env         ("LORR_EPIBTX_LNS_ANNEAL_TOL_RANDOM_ONLY", cfg.planner.epibtx.lns_anneal_tol_random_only);
```
   (env name `_CFG` to avoid colliding with the existing legacy env `LORR_LNS_ANNEAL_TOL` read by
   `lns_anneal_tol()` — keep the ablation env alive, add the config path beside it.)
4. epibtx_lns.cpp `solve()` ~line 341, replace the env read with the map-gated config value:
```cpp
    const double cfg_anneal = get_config().planner.epibtx.lns_anneal_tol;
    const bool   anneal_ro  = get_config().planner.epibtx.lns_anneal_tol_random_only;
    const double cfg_anneal_eff =
        (cfg_anneal > 0.0 && (!anneal_ro || get_map_type() == MapType::RANDOM)) ? cfg_anneal : 0.0;
    const double saved_anneal_tol = std::max(lns_anneal_tol(), cfg_anneal_eff); // env OR config
    const bool best_incumbent = lns_best_incumbent() || saved_anneal_tol > 0.0;
```
   Everything downstream (lines 343-398) already handles `saved_anneal_tol > 0` correctly: it
   runs strict sweeps until `strict_converged` (plateau), then sets `anneal_tol_ =
   saved_anneal_tol` so `consider()` (line 156) lets through `diff`-worsening sacrificial accepts,
   while `best_score`/`best_desires` snapshot (line 362-365) + restore (line 373-398) guarantee
   the returned solution is `>= baseline`.

**Why it compounds with uniform-RO:** Under exp3, the plateau the strict phase converges to is a
*coordination* optimum that consider() can't leave because near-goal high-power agents veto any
move that doesn't improve THEM. Anneal there just thrashes high-power agents — that's why global
anneal was rejected. Under FLAT power on rand, the same plateau is now bordered by sacrificial
moves whose `Σ diff` is *slightly negative for one step then strongly positive after the freed
tail agents advance in subsequent sweeps*. A small `anneal_tol` (e.g. 1–3 "cells", i.e. tol ≈
1.0–3.0 since each `diff` unit is one HM cell under flat) lets the sweep cross that one-step dip;
the next strict-ish sweeps then capture the multi-agent gain. The 76 ms of wasted budget per
rand solve is exactly the fuel. The two levers are multiplicative: flatten makes the escape
*worth it*, anneal makes it *reachable*.

**Predicted effect:** rand (incl. eval rand-A) +1.5–4% ON TOP of uniform-RO; strongest on the
high-dispersion rand-C clone (900 ms budget → more anneal sweeps → more consistently finds the
escape → **also firms dense-total** by lifting the −5.9% rand-C outlier toward the others).
Other maps untouched (random-only gate → byte-identical; maze/room exp3 plateau left strict).

**Risk / edges:** (a) Restore correctness already proven safe (two-phase remove-then-add,
lines 380-396, handles cross-state path overlap + skipped_init). (b) `best_desires = desires`
full-vector copy per *improving* sweep — only when enabled, off-path byte-identical; on rand N is
small so copy cost is trivial vs the 76 ms slack. (c) tol too large → anneal wanders far and
best-incumbent restore just returns baseline (no regression, only wasted budget) → safe failure
mode; sweep tol over {1.0, 2.0, 4.0}. (d) MT/portfolio: each instance has its own `anneal_tol_`
member, no shared state.

**default-off flag:** `LORR_EPIBTX_LNS_ANNEAL_TOL_CFG=<tol>` +
`LORR_EPIBTX_LNS_ANNEAL_TOL_RANDOM_ONLY=1` (config default 0.0 → off → byte-identical).

---

## IDEA C2 — RANDOM-only flattened SEED desire-selection (sacrificial-friendly incumbent)  ★ secondary

(Replaces the prompt's literal "flattened seed order" which is already a no-op — see header. This
targets the seed *desire* each agent picks, not the iteration order.)

**Anchor:** `init_seed_desires` Pass 2, `epibtx.cpp:1104-1126`. For each free agent it walks
`robot_desires[r]` (sorted best-first by `smart_dist`, `epibtx_score.cpp` build at
`epibtx.cpp:1330` + reverse+stable_sort) and greedily takes the **first feasible** op. Under
flat power, the LNS objective rewards tail progress, but the seed is still built greedily
best-first — near-goal agents grab their advancing op first and tail agents get whatever's left,
producing an incumbent that already encodes the exp3-style "near-goal first" bias the flatten is
trying to undo. The LNS then has to *climb out* of a near-goal-greedy basin before it can exploit
flat.

**Exact change (sketch):** add config `seed_flat_random_only` (bool, default false). In Pass 2,
when `(uniform_power active && get_map_type()==RANDOM && seed_flat_random_only)`, change the
free-agent loop to prefer, among feasible candidate ops, the one maximizing the **flat marginal**
`Σ_neighbors diff` rather than the agent's own `smart_dist`-best — i.e. seed toward ops that don't
block neighbors. Minimal implementation: keep the existing first-feasible pick but, before
committing, if the agent's chosen op's endpoint cell is currently occupied/claimed by a
not-yet-seeded tail agent's best op, prefer the next feasible candidate that yields a WAIT/step-
aside (a one-line lookahead against `pos_to_robot_` which is already populated and used in
`update_score` at `epibtx_score.cpp:697`). Bounded: only re-rank the top-K (K=3) feasible
candidates so it stays O(N·K).

```cpp
// epibtx.cpp Pass 2, inside `for (const uint32_t r : order)` free branch (~1112):
if (seed_flat_active) {
    // among first K feasible candidates, pick the one whose endpoint cell is NOT
    // the current cell of a higher-priority-value (tail) neighbor — yield instead of block.
    // fall back to first-feasible if none qualifies (byte-identical seed otherwise).
}
```

**Why it compounds with uniform-RO:** Gives the LNS a *starting incumbent already biased toward
yielding*, so anneal/sweeps spend budget refining sacrificial coordination instead of first
undoing the greedy near-goal grab. Pairs especially well with C1: better seed → fewer sweeps to
plateau → more leftover budget for the anneal escape. On its own (without C1) it shifts the basin
the strict sweeps converge to.

**Predicted effect:** rand +0.5–2% on top of uniform-RO (smaller than C1; seed is one of ~600
sweeps' worth of state, LNS partially overwrites it). Mainly a **robustness** lever — a more
deterministic, less near-goal-greedy seed should reduce run-to-run dispersion (the rand-C
problem) because the LNS starts from a more uniform basin each tick. Other maps byte-identical.

**Risk / edges:** (a) Highest implementation risk of the three — Pass 2 reservation invariants
are delicate (`get_used` feasibility, skipped_init force-or-skip). Must keep the
"first-feasible-or-skip" fallback so a re-rank that finds nothing feasible degrades to today's
exact behavior. (b) Could *hurt* if the yield-bias starves throughput on the seed before LNS
recovers — mitigate by bounding to K=3 and only on RANDOM. (c) Verify `pos_to_robot_` is
populated before Pass 2 (it is: built pre-solve, const through build — `epibtx_score.cpp:669`).

**default-off flag:** `LORR_EPIBTX_SEED_FLAT_RANDOM_ONLY=1` (default false → off → byte-id).
Lower confidence; recommend landing C1 first and only adding C2 if C1's dispersion isn't fully
fixed.

---

## IDEA C3 — RANDOM-only perturbation RESTART from incumbent when sweeps plateau with budget left  ★ secondary

**Anchor:** `epibtx_lns.cpp:350-370` (the sweep `while`), `:345-346` (best snapshot). Verified
NOT budget-bound on rand (`02_results.md:39-40`): the loop reaches `strict_converged` and then,
without anneal, just re-shuffles `order` (line 358) and re-sweeps from the SAME desires — which
on a strict plateau mostly reproduces the same incumbent (sweeps are deterministic given state +
order; shuffle gives weak diversity). The 76 ms of remaining budget is largely wasted re-deriving
the plateau. NOTE: this is **not** cluster-destroy (rejected, random spatial multi-agent destroy
through the SAME consider()). It is a *kick + re-optimize from best-incumbent* (basin-hop / ILS),
which is different because the kick deliberately breaks the plateau's coordination structure and
the re-optimize runs against the FLAT objective where the new basin can score higher.

**Exact change (sketch):** add config `lns_restart_random_only` (bool) + `lns_restart_kick`
(uint, number of agents to perturb). When `strict_converged` AND
`get_map_type()==RANDOM && lns_restart_random_only && budget remains`, instead of (or alongside)
anneal: restore `best_desires`, then **kick** — pick `lns_restart_kick` random agents and
force-rebuild them with `rnd`-rotated op order (reuse the existing `LORR_LNS_RAND_OP_ORDER`
machinery at `epibtx_lns.cpp:177-181`, which is already in `try_build`), then resume strict
sweeps. Capture best across restarts (snapshot already exists). Skeleton:

```cpp
// after strict_converged becomes true, inside the while:
if (restart_active && get_now() < end_time) {
    // restore best, then perturb K agents (semantically-targeted: prefer agents
    // whose flat marginal Σ diff is most negative = the coordination blockers),
    // then continue strict sweeps; best_desires keeps the incumbent safe.
}
```
Targeting the kick at the **lowest-flat-marginal agents** (the ones whose current op blocks the
most neighbor progress under flat) makes this the *semantically-targeted destroy* the prompt
explicitly allows — it destroys the specific blockers, not a random spatial blob, so it attacks
exactly the sacrificial-lock that random-spatial destroy couldn't (random destroy re-solved
through the same exp3 veto; here power is flat AND we target blockers).

**Why it compounds with uniform-RO:** Random-spatial destroy failed because (1) it went through
the same consider() that vetoes sacrificial moves under exp3, and (2) it destroyed arbitrary
agents. Both are fixed here: power is FLAT (sacrificial is accepted) and the kick TARGETS the
coordination blockers (max negative flat-marginal). So the basin-hop lands in a genuinely
different, plausibly-better flat-objective basin instead of re-deriving the same one. Uses the
proven-wasted 76 ms.

**Predicted effect:** rand +1–3% on top of uniform-RO IF the blocker-targeting is right;
overlaps with C1 (both consume the same slack) so they may be partly substitutes — test
separately, not stacked, first. Helps dense-total robustness only if it reduces variance (a
restart that consistently finds the better basin would). Other maps byte-identical.

**Risk / edges:** (a) Medium-high complexity; the kick must use the same remove_path/add_path
+ best-incumbent restore invariants (reuse, don't reinvent). (b) Computing flat-marginal per
agent to pick blockers is O(N·depth) per restart — cheap vs 76 ms but verify it doesn't eat the
budget it's trying to use. (c) If kicked agents can't re-place (skipped_init), fall back to
restoring best and breaking → safe. (d) Substitution risk with C1: do NOT ship both blindly;
A/B each, keep the winner. Lowest confidence of the three because of the substitution overlap
and the blocker-selection heuristic being unvalidated.

**default-off flag:** `LORR_EPIBTX_LNS_RESTART_RANDOM_ONLY=1` + `LORR_EPIBTX_LNS_RESTART_KICK=<K>`
(default off → byte-identical).

---

## Honesty notes / dropped

- **DROPPED — "flattened seed ORDER" (prompt C2 literal):** already done. Under uniform-power,
  `recompute_order_and_power` skips the power-sort (`epibtx.cpp:794`), so `order` is already the
  pure-priority (flattened) order and `init_seed_desires` already iterates it. No-op. Replaced by
  C2 (seed *desire selection*).
- **DROPPED — "more LNS sweeps":** verified not budget-bound (sweeps already ~600, 76 ms idle).
  More sweeps re-derive the plateau. Only a *perturbation* restart (C3) or *acceptance change*
  (C1) can use the slack. The prompt's "verify not-budget-bound before relying on it" → verified
  TRUE, so plain extra-sweeps is dead; C3 is the legitimate form.
- **Ranking:** C1 (anneal-RO) is the clear primary — minimal code (the machinery exists, just
  needs a config field + map gate), strongest compound logic, and directly targets both rand-A
  gain and rand-C dispersion. C2/C3 are secondary refinements; land C1, measure, then add at most
  one of C2/C3 based on whether dispersion remains.

# LENS A — OBJECTIVE-SHAPE refinement that compounds with / supersedes uniform-RO

Scope: PLANNER-INTERNAL only (`src/planner/epibtx*`, `config.hpp/.cpp`). All ideas default-off,
flagship byte-identical when off, `*_RANDOM_ONLY` effect-gate (one flagship, effect gated by
`get_map_type()==MapType::RANDOM`). Goal: push rand-A (eval RANDOM map) further than plain
uniform-RO, OR firm up dense-total robustness (kill the rand-C dispersion) without losing rand-A.

---

## VERIFIED MECHANISM (traced end-to-end, not from comments)

The ONLY place `robot_power[]` enters the objective:
- `EPIBTX::update_score(r, desired, sign)` — **epibtx_score.cpp:663-665**:
  ```cpp
  const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
  cur_score += sign * diff * robot_power[r];
  ```
  `diff` = per-agent distance-progress (smart_dist of WAIT-op `0` minus chosen op). So
  `cur_score = Σ_r progress(r)·robot_power[r]`. Confirmed.
- `consider()` — **epibtx_lns.cpp:152-157**: accept iff `cur_score >= old_score - anneal_tol_`
  (default `anneal_tol_=0` → strict hill-climb). This is the gate that rejects sacrificial moves.
- `robot_power[]` is filled in `recompute_order_and_power()` — **epibtx.cpp:758-792**:
  - uniform branch (the win): `robot_power[r] = is_disable()?0:1` (line 762-765), and the order
    re-sort is SKIPPED (line 794) → order stays priority-sorted, not power-sorted.
  - default branch: `power0=(max_weight-rank)/max_weight ∈(0,1]`, then `power0^exp` (exp=3.0,
    line 777-785, gated `{SIMPLE,RANDOM,ROOM,MAZE}` else 2.0), then optional `obj_power_floor`
    (line 788-790).

**Sacrificial-sign math** (blocker rank-0 power0≈1 waits losing Δ; k tail agents power0≈ε each
gain Δ): `net = Δ·(−1^exp + k·ε^exp) = Δ·(−1 + k·ε^exp)`.
- exp=3 → ε³ tiny → net<0 → rejected (the lock).
- exp=1 → net = Δ·(−1 + k·ε): MIDDLE-rank tails (ε≈0.5) can flip positive, DEEP tails (ε≈0.01)
  still cannot beat a rank-0 blocker unless k large. → **intermediate exp = partial unlock.**
- uniform (weight=1) → net = Δ·(−1 + k) > 0 for any k≥2 → **full unlock.**

**Compound context — `dist_compress` is already ON for RANDOM** (config.hpp:445-453, default
mode=2 LOG1P scale=12, `dist_compress_random_only=true`, set at config.hpp:1873-1875). It
log-compresses backbone distance in `get_smart_dist_IMPL` (epibtx_score.cpp:229-) so far agents
don't dominate the `diff` (comment line 436-439). Net effect: on RANDOM the `diff` magnitudes of
near-goal blocker vs far tails are ALREADY on a comparable (log) scale → that is WHY uniform-RO's
sacrificial sum flips positive so reliably on RANDOM (compress + uniform compound). Any new
power-shape idea below acts on top of these already-compressed diffs.

**Cheap signals available inside `recompute_order_and_power`** (it runs at solve START,
epibtx.cpp:1465 / 895, BEFORE `init_smart_dist_dp` builds `pos_to_robot_` at 1258):
- `robots[r].priority`, rank (`order_weight_scratch[r]`), `is_disable()`. ✔
- `epibtx_deadlock_state().consec_wait_per_agent[r]` — cross-tick consecutive-WAIT counter,
  populated UNCONDITIONALLY every tick by `compute_deadlock_force_rotate` on the flagship path
  (epibtx_solve.cpp:297; updater deadlock_force_rotate.hpp:71-80; already read here at line 808 for
  stuck_tiebreak). Reflects WAIT-count up to the PREVIOUS tick (this tick not yet committed). ✔
- ❌ NOT available: blocker→tail graph, `pos_to_robot_`, collision lists — all built later. So a
  selective flatten cannot key on "who blocks whom" directly; the stuck counter is the cheap proxy.

---

## IDEA A1 — RANDOM-only robot_power_exponent override (milder gradient than full-flat)

**Anchor:** epibtx.cpp:777-785 (`power_exp` selection) + config.hpp:778 (`robot_power_exponent`,
currently GLOBAL, gated `{SIMPLE,RANDOM,ROOM,MAZE}` at 779-781, not random-only).

**Exact change.** Add field `double robot_power_exponent_random` + bool
`robot_power_exponent_random_only` (config.hpp near 778; defaults `3.0` and `false` →
byte-identical). In epibtx.cpp, after line 777:
```cpp
double power_exp = cfg_epibtx.robot_power_exponent;
const MapType power_mt = get_map_type();
const bool power_exp_target = /* {SIMPLE,RANDOM,ROOM,MAZE}, unchanged */;
if (cfg_epibtx.robot_power_exponent_random_only && power_mt == MapType::RANDOM) {
    power_exp = cfg_epibtx.robot_power_exponent_random;   // e.g. 1.0 or 1.5
} else if (!power_exp_target) {
    power_exp = 2.0;
}
```
Env `LORR_EPIBTX_ROBOT_POWER_EXPONENT_RANDOM` + `_RANDOM_ONLY` in config.cpp (mirror line 361/387).
Tested ALONE (uniform-RO off), and is mutually exclusive with uniform (uniform branch returns
early at line 762-765 before exp is read — so if both flags on, uniform wins; document that).

**Why it could beat / firm-up uniform-RO.** Plain uniform fully flattens → it ALSO unlocks
sacrifices that are net-neutral or marginal, which on the noisier rand-C (900ms clone) can churn
the LNS into different local optima run-to-run → the +-6% rand-C dispersion. A *milder* exponent
(1.0–1.5) keeps a shallow priority gradient: it still flips the high-value sacrifices (k tails,
ε≈0.5 mid-rank) positive — capturing most of the rand-A gain — but keeps deep-tail churn
suppressed → **steadier dense-total, less rand-C swing**, while retaining rand-A. This is the
"steadier than full-flat" hypothesis stated in the task, and it's grounded: the sign math shows
exp=1 is a partial unlock, and partial = less churn.

**Predicted magnitude / map.** rand-A: +3..+6% (somewhat below uniform's +6.3% if it under-unlocks;
sweep exp∈{0.5,1.0,1.5}). dense-total: hypothesis is LOWER variance than uniform's 4-run spread
(+1.15%..+5.98%). Honest: it may simply land BETWEEN flagship and uniform — a worse rand-A but
calmer. The deliverable is the variance comparison, not a guaranteed bigger mean.

**Risk / edges.** (1) exp is read in the DEFAULT branch only; if uniform-RO is also on it's a no-op
(uniform returns first) — must be tested standalone. (2) exp also drives the power-sort at line 795
(default branch keeps power-sort; uniform skips it) → a milder exp changes `order` tie-break →
slightly different sweep order, expected. (3) `std::pow(x,1.0)` ≠ exact `x` bitwise vs the 2.0
fast-path, but RANDOM already uses `std::pow` for exp=3 so no NEW non-determinism class. (4)
power_floor (788-790) still applies on top — keep it 0.

**Flag:** `LORR_EPIBTX_ROBOT_POWER_EXPONENT_RANDOM` (value) +
`LORR_EPIBTX_ROBOT_POWER_EXPONENT_RANDOM_ONLY` (bool, default-off).

**Confidence it compounds/firms: 5/10.** Mechanism sound; but it's more likely a *variance* lever
than an additive rand-A gain. Strong candidate specifically for the "firm up dense-total" half.

---

## IDEA A2 — Stuck-proxy SELECTIVE flatten (flatten only locked tails, keep gradient elsewhere)

**Anchor:** epibtx.cpp:758-792 (power fill) + the stuck signal already read at epibtx.cpp:808
(`epibtx_deadlock_state().consec_wait_per_agent`).

**Exact change.** New `bool obj_uniform_power_stuck_random_only` + `uint32_t
obj_uniform_power_stuck_thr` (default false / e.g. 30). Replace the all-or-nothing uniform with a
*per-agent* flatten keyed on the stuck proxy. In the power loop, BEFORE the early-return uniform
branch:
```cpp
const auto &stuck = epibtx_deadlock_state().consec_wait_per_agent;
const bool stuck_sized = stuck.size() == robots.size();
// ... inside the for(r):
if (cfg_epibtx.obj_uniform_power_stuck_random_only && obj_power_mt == MapType::RANDOM
        && stuck_sized) {
    // Flatten to 1.0 ONLY agents that have been stuck >= thr (the locked tails)
    // AND keep the normal exp3 gradient for everyone else.
    if (robots[r].is_disable()) { robot_power[r] = 0.0; continue; }
    if (stuck[r] >= (int64_t)cfg_epibtx.obj_uniform_power_stuck_thr) {
        robot_power[r] = 1.0;          // lift the locked tail to full weight
        continue;
    }
    // else fall through to the normal power0^exp branch below (gradient kept)
}
```
Keep the power-sort (line 795) ON for this mode (do NOT skip it as full-uniform does), so
non-stuck agents retain their priority ordering. Env mirrors in config.cpp.

**Why it compounds with / supersedes uniform-RO.** Plain uniform-RO flattens EVERYONE on RANDOM,
including agents that are NOT in a sacrificial situation — that over-flatten is exactly what risks
churn (and is why full-gate uniform hurt maze/room: it flattened non-sacrificial agents that
SHOULD keep progressing). Selective flatten lifts the weight of precisely the agents the
sacrificial unblock is FOR — the tails that have been WAITing many ticks (the lock victims) —
while leaving the rest of the field on the exp3 gradient. The blocker stays high-power, the locked
tail jumps to power 1.0 → a sacrificial move (blocker −Δ·1 + lockedtail +Δ·1) is now net-zero and
**accepted under `anneal_tol_=0` boundary** (`old_score - 1e-6 <= cur_score`, line 156) → the lock
breaks for the agents that need it, with minimal collateral re-evaluation → **rand-A gain with
lower dense-total variance** than indiscriminate uniform.
This is the task's "selective flatten" reframed onto the ONLY blocker-proxy that is actually cheap
at recompute-time (the stuck counter) — the literal "near-goal blocker + blocked tails" graph is
NOT available there (pos_to_robot_ built later, verified), so this is the feasible form of A2.
NOTE vs DEAD cluster-destroy: that was random SPATIAL agent selection through the same
consider() gate. This is SEMANTIC TARGETING — it changes the objective WEIGHTS of agents
identified as lock-victims, so the very moves cluster-destroy could not make accept-positive now
do. Different mechanism (weight reshape vs neighborhood pick), hence not the same negative.

**Predicted magnitude / map.** rand-A: +4..+7% (could match or beat uniform-RO because it targets
the locks without diluting non-locked agents). dense-total: hypothesis is the BEST variance of the
three — only locked tails reshaped. Tunable via `_stuck_thr` (lower=more aggressive≈uniform,
higher=surgical). Only RANDOM touched → maze/room/fulfill/iron byte-identical.

**Risk / edges.** (1) Timing: `consec_wait_per_agent` is the PREVIOUS-tick count (this tick not yet
committed) — correct "has been stuck" semantics, same as stuck_tiebreak relies on. (2) If
`stuck.size() != robots.size()` (first tick / agent-count change) → `stuck_sized=false` → falls
through to normal gradient (safe, no crash). (3) Interaction with `stuck_tiebreak` (line 805-822):
that re-sorts `order` by stuck desc; harmless and orthogonal (order vs weight). (4) Must NOT skip
the power-sort for mixed weights, else order/weight desync — keep sort ON. (5) thr too low →
degenerates to full-uniform (lose the variance benefit); thr too high → no agents flattened →
no-op. Sweep thr∈{20,30,50}.

**Flag:** `LORR_EPIBTX_OBJ_UNIFORM_POWER_STUCK_RANDOM_ONLY` (bool) +
`LORR_EPIBTX_OBJ_UNIFORM_POWER_STUCK_THR` (uint).

**Confidence it compounds/firms: 7/10.** Strongest of the three. The stuck proxy is verified
available & free; the targeting directly addresses the over-flatten that drives rand-C dispersion;
mechanism is genuinely distinct from the dead cluster-destroy. Primary recommendation.

---

## IDEA A3 — RANDOM-only power_floor (raise tail weight to a floor, keep top gradient)

**Anchor:** epibtx.cpp:788-790 (`obj_power_floor` already exists) + config.cpp:388. The EXISTING
`obj_power_floor` is gated to `power_exp_target` = `{SIMPLE,RANDOM,ROOM,MAZE}` (line 788), NOT
random-only. The task explicitly permits "a RANDOM-only floor variant".

**Exact change.** Add `bool obj_power_floor_random_only` (config.hpp:942 area; default false →
byte-identical). At epibtx.cpp:788:
```cpp
const bool floor_target = cfg_epibtx.obj_power_floor_random_only
        ? (get_map_type() == MapType::RANDOM)
        : power_exp_target;
if (obj_power_floor > 0.0 && floor_target && !robots[r].is_disable()) {
    power = std::max(power, obj_power_floor);
}
```
Env `LORR_EPIBTX_OBJ_POWER_FLOOR_RANDOM_ONLY` in config.cpp (mirror 388/387). Set
`obj_power_floor` e.g. 0.3–0.5 with the random-only gate on.

**Why it could firm-up vs uniform-RO.** Floor `f` makes the weight profile `max(power0^3, f)`:
top agents keep their exp3 gradient (power0^3 > f near rank 0), but the whole tail is clamped to a
FLOOR `f` instead of full 1.0. With f=0.5 a sacrificial `−Δ·1 + 2·Δ·0.5 = 0` → net-zero →
accepted at the anneal boundary (line 156), same unlock as uniform but the BLOCKER keeps weight 1
(gradient preserved at top) → less disruption of high-value agents than full-flat → candidate for
steadier dense-total. It's a one-knob middle ground between flagship (f=0, exp3) and uniform (all
=1).

**Predicted magnitude / map.** rand-A: +2..+5% (f controls unlock strength; prior note says
full-gate floor=0.1 gave rand +2.4% 1-run — a random-only floor=0.3-0.5 should do better and
without the maze/room cost the full-gate carried). dense-total: between flagship and uniform,
likely calmer. Only RANDOM touched.

**Risk / edges.** (1) This is the *weakest-novelty* idea — it's the existing floor with a
random-only gate. If a floor near 1.0 is needed to match uniform's unlock, it just BECOMES uniform
(power0^3 < ~1 for all but rank0 → everything clamped to f≈1) → no gain over uniform-RO, only the
blocker stays >f. Be honest: the useful regime is a MIDDLE floor (0.3-0.5); outside it this
collapses to either flagship or uniform. (2) Floor applies in the default branch only — mutually
exclusive with uniform branch (returns early at 762). (3) power-sort (795) re-orders by the
floored power → many tail ties at exactly `f` broken by index — deterministic, fine.

**Flag:** `LORR_EPIBTX_OBJ_POWER_FLOOR_RANDOM_ONLY` (bool; pairs with existing
`LORR_EPIBTX_OBJ_POWER_FLOOR`).

**Confidence it compounds/firms: 4/10.** Lowest. Cheapest to port (3 lines, reuses existing
mechanism) and a legitimate variance experiment, but its useful regime is narrow and it largely
overlaps uniform-RO at the high end. Keep as a quick A/B fallback, not the lead.

---

## RECOMMENDED ORDER TO TEST
1. **A2** (stuck-proxy selective flatten) — distinct mechanism, targets the dispersion root,
   strongest case for both compounding rand-A AND firming dense-total. Lead candidate.
2. **A1** (RANDOM-only intermediate exponent) — best pure "firm up dense-total" lever; cheap.
3. **A3** (RANDOM-only floor) — cheapest port, narrow useful regime; quick fallback A/B.

All three are standalone vs uniform-RO (uniform's early-return at epibtx.cpp:762 makes them no-ops
if uniform is also on) — so they are ALTERNATIVE power-shapes to compare AGAINST uniform-RO on
rand, not stackable on top of it. The right experiment is a 4-way A/B on rand-A/B/C/D:
flagship-exp3 vs uniform-RO vs A2 vs A1 (and A3), reading per-rand-scenario finished to see which
shape gives the best rand-A mean AND the tightest rand-C spread.

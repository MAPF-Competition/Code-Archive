# iter3 — OBJ_SPEC: iteration-1 implementation spec (objective reshape for EPIBTX_LNS)

Synthesized + code-verified from `obj_weighting.md`, `obj_flow.md`, `obj_progress.md`.
Every line/API below was re-opened in the actual source (paths under
`solution/src/planner/epibtx/`). The base objective is exactly:

```
update_score (epibtx.cpp:1137-1140):
    const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);  // smart_dist_dp lookup
    cur_score += sign * diff * robot_power[r];
```

`cur_score` is `double` (epibtx.hpp:63). `robot_power` is `std::vector<double>` (epibtx.hpp:105).
LNS (`consider`, epibtx_lns.cpp:50-55) accepts iff `old_score - 1e-6 <= cur_score` ⇒ hill-climb.

## TEST
real-sim EPIBTX_LNS throughput, **tunel + dense, 10000 ticks**, `--parallel 16 --threads 1`.
Baseline = all four flags unset (default-off). A change wins only if throughput rises beyond noise.

---

## CRITICAL VERIFIED FACTS THAT SHAPE THE DESIGN

### F1. `recompute_order_and_power` (epibtx.cpp:2029-2103) — exact structure
- `order` sorted by `robots[r].priority` ASC (2032-2034).
- `weight[order[i]] = i` (rank), `max_weight = N+1` (2036-2041).
- per-r loop (2044-2066): `power0 = (max_weight - weight[r]) / max_weight ∈ (0,1]`; disabled → 0;
  `power = (power_exp==2.0) ? power*power : std::pow(power, power_exp)`; `power_exp =
  robot_power_exponent` (default **3.0**, config.cpp:1481) ONLY on `{SIMPLE,RANDOM,ROOM,MAZE}`
  (predicate `power_exp_target`, 2058-2060), else 2.0.
- **order RE-SORTED by `robot_power` DESC** (2068-2070): `std::tie(robot_power[lhs],lhs) > ...`.
- existing `LORR_EPIBTX_STUCK_TIEBREAK` block (2077-2102) uses **local `std::getenv`** idiom —
  the canonical pattern to mirror for new flags read in this function.
- **DOUBLE ROLE of `robot_power`:** (1) objective weight in update_score, (2) build/LNS visit
  order. Changing values changes BOTH. To isolate the objective-weight effect from order, a
  variant uses a separate vector read only in update_score (see W2 below).

### F2. THE FLOW REVERSIBILITY HAZARD (this is the load-bearing finding — verified)
`update_score` is called from `add_path` (epibtx.cpp:1198, AFTER r's cells written) and
`remove_path` (epibtx.cpp:1240, AFTER r's cells wiped). In `try_build` chain push
(epibtx_lns.cpp:99-113):
```
remove_path(to_r); add_path(r); res = try_build(to_r,...);
if REJECTED { remove_path(r); add_path(to_r); ... }   // restore
```
Between r's `add_path` (line 100) and r's `remove_path` (line 112), neighbor `to_r`'s
reservation is REMOVED then later RE-ADDED. So a term `flow(r)` that reads `used_pos` /
`used_edge` (the **planned** reservations of *other* agents) is NOT identical at the +1 and the
−1 ⇒ it does **not telescope** ⇒ the running `cur_score` accumulator drifts.

**`LORR_LNS_BEST_INCUMBENT` is default OFF** (env_flag, epibtx_lns.cpp:31-34). The main LNS loop
(epibtx_lns.cpp:199-238) uses `cur_score` directly as the running accumulator across thousands
of iterations. So drift accumulates. It is NOT a crash (the term never WRITES tables; ASSERTs
guard table ownership only; the `1e-6` slack tolerates float noise) but it corrupts the
hill-climb signal — unacceptable for a clean A/B.

**THE FIX (makes the flow term byte-exact-reversible):** the flow term must read ONLY
`pos_to_robot_` — the static, pre-solve snapshot of which agent **physically stands** in each
cell THIS tick (epibtx.hpp:118; filled in `init_smart_dist_dp` single-threaded BEFORE any build;
used verbatim by the existing blocker-penalty, epibtx.cpp:988). `pos_to_robot_` is CONSTANT
during the entire build + LNS (never mutated by add_path/remove_path). Therefore `flow(r)` is a
pure function of `(r's op geometry, constant snapshot)`, IDENTICAL at the +1 and −1 calls
regardless of chain order ⇒ telescopes exactly ⇒ `cur_score` is restored to the bit on any
rollback. And it is still a genuine flow signal: "does r step into a cell a neighbor is
*currently* occupying / vacating, in the same direction" (convoy / follow-the-leader vs the
agent ahead's real position). This is the design used for the FLOW term F1 below.
(`used_pos`/`used_edge`-based variants are explicitly deferred to a later iteration that pairs
them with `LORR_LNS_BEST_INCUMBENT=1`, which rematerializes the final state from `best_desires`
and neutralizes drift.)

### F3. `get_smart_dist_IMPL` (epibtx.cpp:579-1119) — scale & insertion points (for the progress term)
- `base` (HM endpoint dist, int64) built ~591; congestion lift ends at **line 674** (modifies
  `base` BEFORE compress). `depth = cfg_epibt.depth` in scope; `path = get_nodes_path(node,
  desired)`; `target = robots[r].target` (1-based, 0 = no task).
- compression is `dist_compress_random_only=true` (config.cpp:1395) ⇒ on tunel(SIMPLE)/maze/room
  `dist = raw` (linear HM cells); on rand-*(RANDOM) `dist = 12·log1p(raw)`. A term folded into
  `base` in HM-cell units is treated uniformly with the backbone on every map family.
- `op 0 = WAIT` ⇒ all path-progress quantities are **0 for WAIT** ⇒ the per-step term is
  auto-referenced against standing-still (`smart_dist(r,0)` term = 0). **This is the structural
  anti-gaming property:** a moving op must beat 0; a sacrificial backward FORWARD is clamped to 0
  (NOT negative) ⇒ neutral, never punished ⇒ does NOT recreate the iter1 consider-gate collapse
  (which froze the fleet by forbidding backward steps).
- **The DP is a cache:** LNS reads `smart_dist_dp` (array lookup), does NOT recompute
  `get_smart_dist_IMPL` per iteration. So a term here costs `O(N·|ops|·depth)` ONCE per tick,
  not per LNS iteration. Cheap. (Confirmed: get_smart_dist epibtx.cpp:1122-1124 = pure lookup.)
- early-hit override (807-815): if any `path[d]` cell == target, `dist = d − bonus·(depth−d)`,
  `break`. Arrival is already special-cased — a progress bonus folded into `base` is overridden
  on an arriving op (correct: arrival already wins).

### F4. Verified APIs (exact signatures, file:line)
- `get_hm().get(node, cell) → uint32_t`; unreachable → `HeuristicMatrix::kInvalidDist == 65535`
  (heuristic_matrix.hpp:104,136). MUST guard kInvalidDist.
- `get_operations()[op] → vector<ActionType>` length depth; `ActionType::FORWARD` is the enum.
- `get_graph().get_pos(node) → Position`; `Position::get_pos()/get_dir() → uint32_t`
  (position.hpp:20,26). `dir`: 0=E,1=S,2=W,3=N; `(dir+2)%4` = opposite.
- `pos_to_robot_` is `std::vector<uint32_t>` (epibtx.hpp:118), sentinel `(uint32_t)-1`.
- `robots[r]`: `.node`, `.pos`, `.target` (uint32_t), `.priority` (uint32_t, -1 disabled),
  `.in_delay` (bool), `.is_disable()` (robot.hpp).
- config parse helpers (config.cpp): `parse_nonneg_double_env`, `parse_bool_env`,
  `parse_nonneg_uint_env`. Field+default pattern: `EpibtxConfig` (config.hpp:325), defaults in
  flagship literal (config.cpp:~1390-1500). Both wiring patterns valid; flow terms here use the
  light local-`std::getenv` idiom (matches blocker-penalty epibtx.cpp:959-970 / STUCK_TIEBREAK).

---

## ITERATION-1 CHANGES (4 independent flags, each default-off byte-identical, combinable)

The four are mutually independent: 2 live in `recompute_order_and_power` (weighting), 1 in
`update_score` (flow), 1 in `get_smart_dist_IMPL` (progress). Each guarded so the default path is
the unmodified flagship. Below: the user's KEY asks are covered — **one FLOW/FOLLOW term (#3)**,
**two WEIGHTING variants (#1 power_floor, #2 uniform)**, and **one PATH-PROGRESS term (#4)**.

### Shared helper (add once near the top of epibtx.cpp anonymous namespace, beside g_epibtx_* statics)
```cpp
[[nodiscard]] static bool epibtx_env_flag(const char *name) {
    const char *p = std::getenv(name);
    return (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
}
[[nodiscard]] static double epibtx_env_double(const char *name, double fallback) {
    const char *p = std::getenv(name);
    return (p != nullptr && *p) ? std::atof(p) : fallback;
}
```
(If an `env_flag`/`atof` helper already exists in epibtx.cpp's anon namespace, reuse it instead
of adding a duplicate — check first. epibtx_lns.cpp already has its own `env_flag`.)

---

### CHANGE 1 (PRIORITY 1) — `power_floor`: soft-uniform weighting, dosable
**Flag:** `LORR_EPIBTX_OBJ_POWER_FLOOR` (double, default 0.0 = off).
**Where:** `recompute_order_and_power`, epibtx.cpp:2064→2065 (clamp before `robot_power[r]=power`).
**Insertion (replace lines 2064-2065):**
```cpp
        power = (power_exp == 2.0) ? power * power : std::pow(power, power_exp);
        static const double obj_power_floor =
                epibtx_env_double("LORR_EPIBTX_OBJ_POWER_FLOOR", 0.0);
        if (obj_power_floor > 0.0 && power_exp_target && !robots[r].is_disable()) {
            power = std::max(power, obj_power_floor);
        }
        robot_power[r] = power;
```
**Default-off proof:** `obj_power_floor==0.0` ⇒ the `>0.0` block is skipped entirely ⇒
`robot_power[r]=power` unchanged ⇒ order re-sort (2068-2070) unchanged ⇒ **byte-identical**.
(Even if reached, `std::max(power, 0.0)==power` for `power∈(0,1]`.)
**Why first:** `power0^3` crushes the queue-tail weight to ~0.001 (rank 0.9N → power0~0.1 →
^3~0.001), so LNS barely values low-priority agents' unblocking/convoy moves and sacrifices them
for one near-goal leader's micro-step. A floor of e.g. 0.1 lifts tail contribution ×100 WITHOUT
killing the near-goal-top advantage (top weight ~1.0 ≫ 0.1). It is the *dosable* version of full
uniform — least likely of the weighting ideas to regress dense (top still dominates), most likely
to revive a stalled tunnel column. Cheap, reversible, gated to the test families via the existing
`power_exp_target` predicate (no-op on warehouse/iron/eval).
**Risk:** floor→1 degenerates to uniform (dense risk: smears budget off near-goal completions).
Not gameable (rewards diff>0; all-WAIT → diff=0 → score=0). Sweep floor ∈ {0.05, 0.1, 0.2, 0.3}.
**Test env:** `LORR_EPIBTX_OBJ_POWER_FLOOR=0.1` (then sweep).

### CHANGE 2 (PRIORITY 2) — `uniform_power`: remove priority weighting entirely
**Flag:** `LORR_EPIBTX_OBJ_UNIFORM_POWER` (bool, default off).
**Where:** `recompute_order_and_power`, epibtx.cpp:2044-2070. Two edits.
**Edit A — replace the power computation (lines 2044-2065 body) so that when the flag is on and
the map is a target family, weight = 1 for active agents:**
```cpp
    static const bool obj_uniform_power =
            epibtx_env_flag("LORR_EPIBTX_OBJ_UNIFORM_POWER");
    const MapType power_mt_outer = get_map_type();
    const bool uniform_target =
            power_mt_outer == MapType::SIMPLE || power_mt_outer == MapType::RANDOM ||
            power_mt_outer == MapType::ROOM   || power_mt_outer == MapType::MAZE;
    for (uint32_t r = 0; r < robots.size(); r++) {
        if (obj_uniform_power && uniform_target) {
            robot_power[r] = robots[r].is_disable() ? 0.0 : 1.0;
            continue;
        }
        double power = (max_weight - weight[r]) * 1.0 / max_weight;
        if (robots[r].is_disable()) {
            power = 0;
        }
        double power_exp = get_config().planner.epibtx.robot_power_exponent;
        const MapType power_mt = get_map_type();
        const bool power_exp_target =
                power_mt == MapType::SIMPLE || power_mt == MapType::RANDOM ||
                power_mt == MapType::ROOM || power_mt == MapType::MAZE;
        if (!power_exp_target) {
            power_exp = 2.0;
        }
        power = (power_exp == 2.0) ? power * power : std::pow(power, power_exp);
        robot_power[r] = power;
    }
```
**Edit B — guard the power-desc re-sort (lines 2068-2070) so uniform keeps priority-asc order
(else the secondary sort degenerates to sort-by-index):**
```cpp
    if (!(obj_uniform_power && uniform_target)) {
        std::stable_sort(order.begin(), order.end(), [&](uint32_t lhs, uint32_t rhs) {
            return std::tie(robot_power[lhs], lhs) > std::tie(robot_power[rhs], rhs);
        });
    }
```
**Default-off proof:** flag unset ⇒ `obj_uniform_power=false` ⇒ per-r else-branch computes
`power0^exp` exactly as today; the `!(...)` guard is true ⇒ re-sort runs ⇒ **byte-identical**.
**Why:** cleanest contre-experiment to "priority^exp is crude": every advancing agent worth the
same ⇒ LNS maximizes how many agents collectively step toward goal ≈ throughput. Strongest
expected on tunel (whole column advancing beats one leader+1). Combinable with the flow term.
**Risk:** dense — the top near-goal weight exists deliberately (config.hpp:632, "sharper top →
dense throughput"); uniform may smear budget across far agents while a near-goal stalls → arrivals
drop. If dense regresses but tunel rises, gate SIMPLE-only via a `*_SIMPLE_ONLY` follow-up flag.
**Test env:** `LORR_EPIBTX_OBJ_UNIFORM_POWER=1`.

### CHANGE 3 (PRIORITY 1 — the user's KEY ask) — `follow_bonus`: convoy / follow-the-leader
**Flag:** `LORR_EPIBTX_OBJ_FOLLOW_LAMBDA` (double, default 0.0 = off).
Companion `LORR_EPIBTX_OBJ_FOLLOW_SAMEDIR` (bool, default ON) = require neighbor heading ≈ r's
move heading (true convoy, not a perpendicular crosser).
**Where:** `EPIBTX::update_score`, epibtx.cpp:1137-1140 — append a guarded block AFTER the
existing `cur_score += sign * diff * robot_power[r];`. The whole objective lives here; `sign`
carries the add/remove polarity so the term auto-reverses.
**Insertion (after line 1139, inside update_score):**
```cpp
    static const double obj_follow_lambda =
            epibtx_env_double("LORR_EPIBTX_OBJ_FOLLOW_LAMBDA", 0.0);
    if (obj_follow_lambda > 0.0 && !pos_to_robot_.empty()) {
        static const bool follow_samedir =
                []() { const char *p = std::getenv("LORR_EPIBTX_OBJ_FOLLOW_SAMEDIR");
                       return (p == nullptr) || (p[0] != '0'); }();   // default ON
        const uint32_t depth = get_config().planner.epibt.depth;
        const auto &nodes = get_operations_map().get_nodes_path(robots[r].node, desired);
        const auto &poses = get_operations_map().get_poses_path(robots[r].node, desired);
        double follow = 0.0;
        for (uint32_t d = 0; d < depth; d++) {
            const uint32_t cell = poses[d];
            const uint32_t node_d = nodes[d];
            if (cell == 0 || node_d == 0) {
                continue;
            }
            const uint32_t prev_cell = (d == 0)
                    ? get_graph().get_pos(robots[r].node).get_pos() : poses[d - 1];
            if (cell == prev_cell) {                       // r did not move into a new cell
                continue;
            }
            if (cell >= pos_to_robot_.size()) {
                continue;
            }
            const uint32_t occ = pos_to_robot_[cell];      // who PHYSICALLY stands in C now
            if (occ == static_cast<uint32_t>(-1) || occ == r) {
                continue;                                  // F2 RULE: never count r itself
            }
            bool dir_ok = true;
            if (follow_samedir) {
                const uint32_t my_dir = get_graph().get_pos(node_d).get_dir();
                const uint32_t nb_dir = robots[occ].pos.get_dir();
                dir_ok = (my_dir == nb_dir);
            }
            if (dir_ok) {
                follow += 1.0;
            }
        }
        cur_score += sign * obj_follow_lambda * follow * robot_power[r];
    }
```
**Default-off proof:** `obj_follow_lambda==0.0` ⇒ block skipped ⇒ update_score is exactly the two
flagship lines ⇒ **byte-identical**.
**Why throughput (the core flow signal):** the base objective is indifferent between "r advances
into empty space" and "r advances into a cell where the leader stands (about to vacate)" — both
give the same HM progress. Only the latter is a *sustainable convoy step*: the corridor shifts as
a unit. Rewarding stepping into the cell occupied by a same-heading neighbor biases LNS toward the
moves that keep a tunnel flowing tick-after-tick — the difference between a tunnel that drains and
one that jams. The same-dir gate prevents crediting a perpendicular crosser. This is exactly the
user's #2 ("convoy / follow-the-leader") and is gate-safe: a WAIT op moves into no new cell ⇒
contributes 0 ⇒ cannot be raised by *dropping* a sacrificial move (no iter1-gate collapse).
**Reversibility:** reads ONLY `pos_to_robot_` (constant snapshot, F2) + r's own op geometry +
neighbor's *current* heading (also constant) ⇒ `follow(r)` identical at +1/−1 of r regardless of
chain order ⇒ `cur_score` byte-exact on rollback. Excludes `occ==r`. **No best_incumbent needed.**
**Cost:** O(depth) per update_score call → same order as the base; ~1 table read + 2 dir lookups
per step. Cheap.
**Risk:** (a) over-reward could pack agents tightly behind a leader even when a parallel lane is
faster — if sweeps show over-packing, cap the per-agent contribution at 1 step (count only the
first vacate-follow). (b) `pos_to_robot_` is the leader's CURRENT cell, not its post-op cell —
intentional: it is the constant, reversible signal, and over a 3-tick horizon "step toward where
the agent ahead stands" is a sound convoy proxy. (c) On open dense, convoy is rare ⇒ may be near-
neutral there; value concentrates on tunel. If dense regresses, add a SIMPLE-only gate later.
**Test env:** `LORR_EPIBTX_OBJ_FOLLOW_LAMBDA=2` (then sweep {1,2,4,8}; toggle SAMEDIR=0).
NOTE on units: the base step term is `diff·robot_power`, where `diff` is in the
compressed/`·ops_size` band (hundreds–thousands raw). `follow` is a count ≤ depth. Sweep λ across
{1,2,4,8}; if even λ=8 is swamped by the base, escalate the sweep — do NOT silently rescale.

### CHANGE 4 (PRIORITY 2 — user's #3) — `path_progress`: per-step forward HM-reduction
**Flag:** `LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA` (double, default 0.0 = off).
**Where:** `get_smart_dist_IMPL`, epibtx.cpp — insert AFTER the congestion block (after line 674),
BEFORE the movement-heatmap comment (line 675). Folds into `base`, compressed uniformly with the
backbone (F3).
**Insertion (after line 674):**
```cpp
    static const double obj_path_progress_lambda =
            epibtx_env_double("LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA", 0.0);
    if (obj_path_progress_lambda > 0.0 && target != 0) {
        const auto &op = get_operations()[desired];
        uint32_t prev_node = robots[r].node;
        double progress = 0.0;
        for (uint32_t d = 0; d < depth; d++) {
            const uint32_t cur_node = path[d];
            if (cur_node != 0u && op[d] == ActionType::FORWARD) {
                const uint32_t h_prev = get_hm().get(prev_node, target);
                const uint32_t h_cur  = get_hm().get(cur_node, target);
                if (h_prev != HeuristicMatrix::kInvalidDist
                    && h_cur != HeuristicMatrix::kInvalidDist
                    && h_prev > h_cur) {
                    progress += static_cast<double>(h_prev - h_cur);
                }
            }
            if (cur_node != 0u) {
                prev_node = cur_node;
            }
        }
        int64_t bonus = static_cast<int64_t>(obj_path_progress_lambda * progress);
        if (bonus > base) {           // keep base >= 0 (raw=base+depth feeds log1p)
            bonus = base;
        }
        base -= bonus;                // BONUS ⇒ subtract (lowering dist raises score diff)
    }
```
**Default-off proof:** `obj_path_progress_lambda==0.0` ⇒ block skipped ⇒ `base` unchanged ⇒
**byte-identical** (same idiom as early_hit_bonus/idle_tail_penalty already in this file).
**Why throughput:** the endpoint score collapses a clean F-F-F run (3 cells of real motion) and an
R-R-F spin (1 cell) to the same value when geometry lines up — but the first delivers 3× the
displacement and is far less likely to stall. Crediting per-step *forward HM-reduction* makes LNS
prefer ops that actually advance cells toward goals within the horizon. "Net forward cells
committed per tick" is the physical substrate of throughput (arrivals = delivered displacement).
This is the user's #3 (multi-step / path-aware progress). Gate-safe (F3): WAIT=0 floor, a
backward FORWARD is clamped to 0 (neutral, never punished) ⇒ does not recreate the iter1 collapse.
**Reversibility:** N/A — this is a single-agent DP-cache term (reads only HM + r's own op), filled
once per tick before any build; no neighbor dependence, no add/remove interaction.
**Cost:** depth extra HM lookups (O(1) each) per (r,op) ⇒ O(N·|ops|·depth) ONCE per tick. Cheap.
**Risk:** double-counts the endpoint signal on top of base — keep λ small (sweep {0.25,0.5,1.0});
the clamp keeps base≥0 so it can only ADD preference for motion, never invert the backbone.
Magnitude is log1p-squashed on RANDOM (matches base), linear on maze/room/tunnel (matches base).
LNS is single-agent-blind here, so it could pick a high-forward-sum global config with more head-
on conflicts — but a backward step gets 0 (not negative) so tunnels are not punished; expect
map-neutral. If a tunnel regression appears, add `*_RANDOM_ONLY` gate (allowed pattern).
**Test env:** `LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA=0.5` (then sweep {0.25,0.5,1.0}).

---

## ORDERING / BYTE-IDENTICAL PROOF PLAN
1. Add the shared helpers (CHANGE-block §"Shared helper") — pure additions, no call sites yet.
2. CHANGE 1 + CHANGE 2 both edit `recompute_order_and_power`. Apply CHANGE 2 first (it rewrites
   the per-r loop body 2044-2066 and guards the re-sort), then nest CHANGE 1's floor-clamp inside
   the CHANGE-2 else-branch (right after `power = (power_exp==2.0)?...`). They compose: uniform on
   → weight=1 (floor irrelevant); uniform off + floor>0 → `max(power0^exp, floor)`.
3. CHANGE 3 (update_score) and CHANGE 4 (get_smart_dist_IMPL) are isolated single-function edits.
4. **Byte-identical proof:** with NO env vars set, every guard (`>0.0`, `env_flag` false) is
   false ⇒ recompute computes `power0^exp` + re-sorts (CHANGE 1/2 skipped), update_score is the
   two flagship lines (CHANGE 3 skipped), get_smart_dist_IMPL leaves `base` untouched (CHANGE 4
   skipped). Confirm via a baseline-vs-baseline A/B run (both arms env-unset) — they must produce
   identical throughput / identical out.json. This is the gate before any flag-on arm.
5. First A/B arms (tunel+dense, 10k, parallel 16 threads 1), one flag at a time:
   `LORR_EPIBTX_OBJ_POWER_FLOOR=0.1` | `LORR_EPIBTX_OBJ_UNIFORM_POWER=1` |
   `LORR_EPIBTX_OBJ_FOLLOW_LAMBDA=2` | `LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA=0.5`.
   FOLLOW and PATH_PROGRESS are the two on-mission terms (flow + path-aware) — prioritize them.

## DEFERRED (not iteration 1, noted so later agents don't re-derive)
- `headon_penalty` (used_edge counter-edge) and `soonblock_penalty` (used_pos planned) — both read
  the **LNS-varying** reservation tables ⇒ subject to the F2 drift hazard ⇒ require pairing with
  `LORR_LNS_BEST_INCUMBENT=1`. Defer to an iteration that A/Bs them WITH best_incumbent on.
- `near_goal_power` / `distance_power` (W-lens B/E) — orthogonal weighting variants; try after the
  power_floor/uniform verdict (they answer "is it distance, not priority").
- `arrival_bonus` (post-multiply) and `detour_penalty` (RANDOM-only) — progress-lens C3/C2; C2 is
  the highest tunel-regression risk (punishes the corridor-clearing backstep) → RANDOM-only when
  ever enabled. Try after path_progress.

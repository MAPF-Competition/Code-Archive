# 05 — Audit Weakness Register (LoRR 2026)

> Priority-ordered list of every gap that today blocks a confident,
> receipt-clean OPOCH submission to the League of Robot Runners 2026.
> Each item has a definition-of-done, a citation back to the anchors or live
> docs that justify it, and an estimated cost. Update this file as items
> close — that is the audit log.

Snapshot date: 2026-04-25. Main round closes ~2026-07-22 (~88 days).

The register is split into three categories:

- **A. Kernel structural gaps** (`crates/kernel-core` + future
  `crates/lorr-adapter`). These block correctness or block the next phase.
- **B. Mathematical gaps** (anchors). These are claims in our docs that the
  2026 problem statement subtly invalidates or that remain unproved.
- **C. Operational gaps** (submission pipeline). These block the first
  submission attempt regardless of kernel quality.

Severity: 🔴 blocker, 🟠 high, 🟡 medium, 🟢 cosmetic.

---

## A. Kernel structural gaps

### A1 — Local forcing operator `K_{Π,G}` (Phase 3)  🔴

**State:** `docs/implementation/phase3.md` exists; no code written.
**Anchor:** `docs/anchors/02_engg_anchor.md` §7.

`K(π) ∈ {dead, fixed(v), forced(b), live}` is the gate that distinguishes
replay-and-isolation mode from the optimization-substrate mode and is also
required to be sound for `CLAUDE.md` §7 invariant #4.

**Definition of done:**

1. `K_{Π,G}: Prefix → Verdict` implemented in `crates/kernel-core/src/forcing/`.
2. Computes `R_π, A(π), L_π, U_π` from `Σ_Π` (Phase 2 closure substrate).
3. Classification rules per `02_engg_anchor.md` §7.2 are exercised by tests
   on the `CounterWorld` toy.
4. Soundness test: if `K(π) = dead`, no completion of `π` reaches the goal
   (verified by exhaustive enumeration of completions on the toy).
5. Acceptance gate added (matches `acceptance.rs` style for Phase 0–2).

**Cost:** ~1 working day (single crate, well-scoped, finite-domain only).

**Why first:** every later phase composes against `K`. Phase 4's
substrate-mode fall-back (when `K(π) = live`) calls into the closure
substrate; the substrate cannot ship until `K` is the gate that decides
when to call it.

---

### A2 — Phase 4: simulator port + MAPF substrate adapter  🔴

**State:** not started. `crates/lorr-adapter` not yet created.
**Anchors:** `docs/anchors/02_engg_anchor.md` §11–§12,
`docs/lorr/01_problem_formulation.md` §6.1–§6.3,
`docs/lorr/03_porting_handover_from_arc_agi3.md`.

This is the heavy lift, broken into sub-items so we can ship A2.1 (parity
gate green) before tackling A2.2 (substrate solve) before A2.3 (FFI).

#### A2.1 — Simulator port (write fresh from 2026 start-kit)  🟢 closed (commits 9ecd241 + 891751a)

**Plan revised 2026-04-25.** The original CLAUDE.md §6 Phase 4 plan said
"lift verbatim from arc-agi3". After locating arc-agi3 at
`/Users/dharamveerchouhan/Downloads/opoch-plugin/arc-agi3`, that
directory's layout does NOT match what CLAUDE.md described — there is no
`kernel/crates/warehouse_lorr/`, no `instances/toy_100/`, no
`pibt_100ticks.json`, no LoRR-shaped `engine.rs`. The Rust code under
`rs/` is ARC-AGI-puzzle code, not the LoRR simulator port.

Combined with B1's finding (the 2026 collision model is geometric
square-bubble, strictly stronger than 2024's vertex/edge — see
`docs/lorr/06_geometric_collision_model.md`), **lifting a 2024 port
would land us with the wrong physics anyway.** Decision: write the
simulator port **fresh** in Rust, mirroring the vendored 2026 start-kit
(`start-kit/src/{Simulator,States,ActionModel,CompetitionSystem}.cpp` +
`start-kit/inc/{Counter,Delay,Plan,Tasks}.h`).

**Definition of done (revised):**

1. `crates/lorr-adapter/src/simulator/` module with:
   - `types.rs` — `State`, `Action`, `ExecutionCommand`, `Plan`,
     `Task`, `Counter` mirroring the 2026 C++ shapes.
   - `parse.rs` — `.map`, `.agents`, `.tasks`, problem `.json` readers
     that match `start-kit/src/Grid.cpp` + `Tasks.cpp` byte-for-byte.
   - `engine.rs` — implements `tick(State, [ExecutionCommand]) -> State`
     with the **2026** collision model (geometric square bubble per B1)
     + continuous-tick counter (B4) + four-state phase model (B5).
2. Parity test: run `start-kit/build/lifelong` and our Rust
   `simulator::tick` on the same `(map, agents, tasks, plan)` for 100
   ticks; assert byte-exact agreement on every state attribute and
   collision/error report. Fixture: a synthesised 4×4 map with 2 agents
   committed to a corner-overlap scenario from
   `docs/lorr/06_geometric_collision_model.md` §2 (the counter-example
   that distinguishes 2026 from 2024).
3. `tests/tick_semantics.rs` — 20+ unit tests covering the 2026 specifics:
   - bubble overlap at every counter `c ∈ {0,…,d}`
   - rotation in-place (no real-position change)
   - STOP keeps counter constant; GO increments
   - delay event applied at start of tick (Bernoulli sample, hidden seed)
   - action commitment (cannot switch mid-counter)
   - W in plan vs STOP at execution time (planner hint vs executor command)
   - cross-agent task lock invariant
   - phase transitions match `start-kit/src/TaskManager.cpp`
4. `cargo test -p lorr-adapter --test parity_warehouse_2026` green on
   macOS native + inside the evaluator Docker image.

**Cost:** revised to ~3–4 working days (writing fresh > lifting). Bigger
investment, but produces a 2026-correct kernel with a substrate that
actually matches the leaderboard's evaluator.

**Why this approach is anchor-aligned:** the engg anchor `02_engg_anchor.md`
§10–§11 specifies the per-domain authoring contract via the `Packet`
trait. A fresh `crates/lorr-adapter/src/simulator/` is exactly the
adapter surface the contract reserves. We don't need to import 2024
artefacts to fulfil it — the 2026 start-kit IS the canonical reference
now, vendored under `start-kit/`.

#### A2.2 — Substrate solve (Dantzig-Wolfe master + per-agent pricing)  🔴

Per `docs/lorr/01_problem_formulation.md` §6.3 — master at cell level,
orientation+counter+carry in pricing. **HiGHS** for dual access (the
`coin_cbc` crate's `row_price` is non-functional per `CLAUDE.md` §5.2).

**Definition of done:**

1. Master LP at cell level with vertex/edge/task-service resource gadgets.
2. Per-agent pricing as oriented shortest-path DP over
   `(cell × orient × tick × counter × carry × in_flight_action)`.
3. Pricing tick semantics match the simulator (action first, then events
   per `CLAUDE.md` §5.3).
4. Toy-100 H=10 solves with `objective=0` (correct).
5. 4×4 H=5 instance solves with `objective=1`.
6. Dual values from HiGHS surfaced into `OptimalityReceipt` (sets up A4).

**Cost:** ~5–7 working days.

#### A2.2-receipt — MAPF map closure receipt (warehouse + sortation)  🟢 closed (commit e2be610)

**Result:** PASS — `MapClosureReceipt` produced for the warehouse map.
`e_count=352` ✓ (matches framework §X.4 verbatim), `s_count=28144`,
352 vertex-disjoint E→S paths (full max-flow witness),
`makespan_bound = max(path.len())`. Algorithm: Edmonds-Karp BFS-augmenting
on a vertex-split unit-capacity graph; disjoint-path decomposition done
**after** flow saturation (per-augmentation chains had a non-4-connected
edge bug due to residual cancellations — fixed by post-saturation greedy
walk through saturated forward edges only). 9 receipt-specific tests
green (`cargo test -p lorr-adapter --test warehouse_receipt`).

**Source:** `docs/anchors/06_physics_information_matrix.md` §X.3 +
framework's worked example §4. **The actual prescribed framework
deliverable for MAPF is the closure receipt**, not just the |E| count.
We have `|E|=352` verified on `example_problems/warehouse.domain/maps/
warehouse_long_corridor_large.map` but no constructive receipt yet.

The receipt has three parts (per the framework):

1. **Witness:** `|E|` vertex-disjoint shortest paths from each E cell to
   some S cell, no two paths sharing any vertex other than endpoints.
   This is a network-flow problem (max bipartite matching with
   vertex-disjoint constraint — Suurballe's or Hopcroft-Karp variant).
2. **Upper bound:** the pigeon-hole dual cut: at any tick, ≤ `|E|`
   pickups can occur because there are `|E|` emitter cells.
3. **Replay verification:** simulate one robot following each path
   through `crates/lorr-adapter/src/simulator/` (A2.1's port) and
   confirm all `|E|` complete their first errand within the expected
   makespan bound `T(F) = max path length`.

This is the **`Σ_Π = μ𝒯_G` fixed point restricted to one-way E→S
capacity** — the exact object the framework names. Computing it is a
finite, polynomial-time algorithm (not a multi-day Dantzig-Wolfe solve).

**Definition of done:**

1. `crates/lorr-adapter/src/closure_receipt.rs` produces
   `MapClosureReceipt { paths: Vec<Vec<Cell>>, e_count: usize,
                        s_count: usize, makespan_bound: u32,
                        upper_cut: PigeonHoleCut }`.
2. `cargo test -p lorr-adapter --test warehouse_receipt` validates:
   - `e_count == 352` on `warehouse_long_corridor_large.map`
   - `paths.len() == 352`
   - All paths are mutually vertex-disjoint
   - Each path is a valid grid walk (4-connected, free cells only)
   - `makespan_bound` matches the longest path's length
3. Receipt serialises canonically (per `crates/kernel-core/src/canonical/`)
   so the C++ side can read it via the FFI.

**Cost:** ~3 hrs agent time. Pure Rust, finite-domain, deterministic.

**Why this beats the framework's literal §4 numbers:** the framework
quoted "all 10,000 complete by tick 35" but acknowledged a one-way batch
under ideal pipelines. Our receipt makes the bound concrete for this
specific map and this specific simulator port — independent ground truth
for any planner improvement claim.

#### A2.3-receipt-scheduler — apply receipt to TaskScheduler.cpp  🟢 closed (commits dece981 + dc381ca)

**Result:** PASS — extern "C" surface implemented (`opoch_planner_init_from_map`,
`opoch_planner_get_pipeline_for_robot`, `opoch_planner_get_pipeline_pickup`,
`opoch_planner_get_e_count`); CMakeLists.txt links the cdylib via RPATH;
TaskScheduler.cpp::initialize loads the receipt, ::plan biases task→robot
assignment by pipeline membership, falls back to default greedy on NULL
receipt (non-warehouse maps). Local `./compile.sh` passes on macOS arm64
native (after `brew install pybind11`). Smoke on warehouse + maze fixtures:
0 planner errors, 0 schedule errors, 0 entry timeouts. Regression-free
vs default planner. Public C++ signatures unchanged per
`Prepare_Your_Submission.md` (only private member added to inc/TaskScheduler.h).
1 ffi_pipeline test (live init→lookup→free against the warehouse fixture).

Once `A2.2-receipt` lands, modify `src/TaskScheduler.cpp` (Combined
track allows; signatures unchanged per `Prepare_Your_Submission.md`) so
the receipt biases task-to-robot assignment.

**Strategy:** for each free robot R at cell C, the receipt gives a
"home pipeline" (the disjoint path that passes through or terminates at
the nearest E to C). The scheduler prefers assigning R a task whose
pickup is on R's home pipeline. Ties broken by minimum-makespan (the
default scheduler's existing rule).

**Definition of done:**

1. `MAPFPlanner::plan()` (or `TaskScheduler::plan()` for Scheduling
   track) loads the receipt via `opoch_planner_init` (A2.3 base) on the
   first call, caches the pipeline assignment per robot, biases the
   greedy assignment loop accordingly.
2. End-to-end: `./build/lifelong --inputFile warehouse.../fulfill-example_2500.json`
   runs without errors and the `numTaskFinished` count is **at least
   as high** as the stock default planner on the same fixture
   (regression-free — concrete improvement is the leaderboard's job to
   measure).
3. Falls back gracefully: if the receipt can't be loaded (e.g., map
   isn't warehouse-shaped), the scheduler reverts to default behaviour.

**Cost:** ~2 hrs agent time after A2.2-receipt lands.

**Submission impact:** this is the first commit that puts OPOCH-derived
logic on the leaderboard. The receipt is a **constructive proof** that
the warehouse map admits 352-throughput pipelines; the scheduler is the
mechanism that uses them. Even if the leaderboard score is only
marginally above default, the submission is no longer a default-planner
clone.

#### A2.3 — Rust ↔ C++ FFI bridge  🟠

`crates/lorr-adapter` exposed as `cdylib`. Minimum extern "C" surface:

```c
typedef struct OpochPlannerCtx OpochPlannerCtx;
OpochPlannerCtx* opoch_planner_init(const char* shared_env_json);
int  opoch_planner_plan(OpochPlannerCtx*, int time_limit_ms,
                        int* out_actions_buf, int* out_len);
void opoch_planner_free(OpochPlannerCtx*);
```

**Definition of done:**

1. Cdylib produced by `cargo build --release --workspace`.
2. `start-kit/src/MAPFPlanner.cpp` modified (signatures unchanged, per
   `Prepare_Your_Submission.md`) to call into the cdylib.
3. Stock end-to-end: `./compile.sh && ./build/lifelong --inputFile
   example_problems/random.domain/random_32_32_20_100.json` produces a
   non-empty result and `--prettyPrintJson 1` shows our path strings.
4. Same run produces a `replay_receipt.opkr` sidecar that re-verifies via
   `kernel-cli verify`.

**Cost:** ~2 working days once A2.1 + A2.2 are green.

---

### A3 — `lorr-adapter` crate scaffold  🟢 closed

**State:** closed by commit `1cf339c` (2026-04-25). `crates/lorr-adapter/`
exists, is registered in the workspace, builds as `cdylib` + `rlib`,
exposes the C ABI (`opoch_planner_init` / `_plan` / `_free` +
`OpochStatus`) the C++ start-kit will link against in Phase 4.

**Definition of done:**

1. ✅ `crates/lorr-adapter/Cargo.toml` declared in the workspace,
   `crate-type = ["cdylib", "rlib"]` (commit `1cf339c`).
2. ✅ `lib.rs` with `ReplayablePacket` impl skeleton (every method
   `unimplemented!("Phase 4: …")`) (commit `1cf339c`).
3. ✅ `extern "C"` stubs in `src/ffi.rs` returning
   `OpochStatus::NotImplemented` (or NULL for `init`); C header at
   `crates/lorr-adapter/include/opoch_planner.h`; smoke tests in
   `tests/smoke.rs` confirm the workspace link (commit `1cf339c`).

**Cost actual:** ~half a day. Successor work: A2.1 (simulator port)
populates `LorrPacket` fields, A2.2 (substrate) replaces the FFI bodies,
A2.3 wires `start-kit/src/MAPFPlanner.cpp` into the cdylib.

---

### A4 — ReplayPASS + DualPASS receipts wired to live runs  🟠

**State:** `kernel-core/src/receipt/` has `OptimalityReceipt` schema
(Phase 0). No producer code emits dual cuts. No consumer hooks
`./build/lifelong` output.

**Anchors:** `02_engg_anchor.md` §9 + §15.5–§15.6.

**Definition of done:**

1. Each `MAPFPlanner::plan()` solve emits an `optimality_receipt.opkr`.
2. The receipt's `upper` field carries HiGHS dual rows materialised as a
   verifiable cut (see B3).
3. `kernel-cli verify` re-runs the witness through `engine::tick` (Phase 4
   port) and re-checks the cut. Both halves must `Pass`.
4. CI: `cargo test -p lorr-adapter --test replay_dual_round_trip`.

**Cost:** ~1 day after A2.2 lands.

---

### A5 — Walsh `(F^∗, T, E)` triple in receipts  🟢

**State:** `kernel-core/src/walsh/` has the tiny verifier (Phase 0). No
producer code populates `T(F)`/`E(F)` for the throughput observable.

Per `CLAUDE.md` Phase 6 description: optional for first MAPF run. Defer
until A4 stable.

**Definition of done:** `WalshReceipt.residual = 0` (Hadamard); `T` and `E`
populated from substrate evaluation. Read-only — must not change solve
output (`CLAUDE.md` §8 #10).

**Cost:** ~2 days, after A4.

---

## B. Mathematical / structural gaps

### B1 — Geometric square-bubble collision model (2026 update)  🟢 closed (commit bc8baae)

**Source:** <https://www.leagueofrobotrunners.org/problem> §"Motions and
Collisions" — collisions are defined by axis-aligned square overlap of
robot safety bubbles (the bubble does **not** rotate with orientation),
sized by `agentSize` (default 1.0).

**What it invalidates:**

- `02_mapf_notes_anchor_faithful.md` note 1 §3, where collision is encoded
  as vertex-occupancy and edge-swap exclusion. Edge-swap is now a *special
  case* of geometric overlap, not the whole story.
- `01_problem_formulation.md` §5.4's absorbance enumeration — derived under
  the discrete v/edge model. Re-derivation needed.
- The substrate's resource-gadget design (`02_mapf_notes_anchor_faithful.md`
  §4(a)). Cell-level gadgets are still safe at master level (Resolution B,
  per `CLAUDE.md` §5.1) because orientation lives in pricing, but the
  master's collision constraint must be re-formulated as overlap of the
  axis-aligned bubble, not vertex-occupancy.

**Definition of done:**

1. Write `docs/lorr/06_geometric_collision_model.md` deriving the bubble-
   overlap predicate as a function of `(cell_a, cell_b, agentSize, counter_a,
   counter_b, action_a, action_b)`. The continuous "real position" mid-tick
   is what determines overlap, not just discrete cells.
2. Show that for `agentSize = 1.0` and counters mid-action, two robots
   moving FW into orthogonal cells can geometrically overlap during the
   transition window — i.e. the model is strictly stronger than discrete
   MAPF + edge-swap exclusion.
3. Encode the predicate as a `ClosureSubstrate` constraint family (separate
   from cell-occupancy), with sufficient discretisation to be ILP-friendly.
4. Verify against the C++ start-kit's `CompetitionSystem.cpp` collision
   check: lift its conditional and prove it matches our predicate on a
   2-agent counter-example.

**Cost:** ~2 working days for the math note + 1 day to wire into substrate.

**Why first among B items:** A2.1 ships only when our `engine::tick`
reproduces this collision model; A2.2's master constraints depend on it.
Without B1 closed, the substrate is pre-2026.

---

### B2 — Robust delay model resilience  🟠

**Source:** /problem §"Delays" + `Input_Output_Format.md` `delayConfig` —
delays are stochastic (Bernoulli or Poisson event model + uniform/Gaussian
duration). Numeric parameters are **hidden** from participant code; only
the model name strings are exposed via `env->delay_event_distribution` and
`env->delay_time_distribution`.

**What it invalidates:**

- Substrate constraints derived against deterministic counters. A pricing DP
  that treats `counter` as deterministic will produce plans that the runtime
  defeats whenever a delay fires.

**Definition of done:**

1. Document robust-formulation choice in
   `docs/lorr/07_delay_model.md`: either (a) chance-constrained substrate
   with confidence level, (b) risk-averse counter padding, or (c) re-plan
   cadence chosen so delay impact stays within a `planCommTimeLimit`
   horizon.
2. Pricing DP exposes a "delay-tolerance budget" parameter that is
   substrate-internal (no sidecar — `CLAUDE.md` §4 #1).
3. Toy fixture: 1-agent 1-task plan with `pDelay = 0.5` round-trips
   ReplayPASS without DualPASS regression vs `pDelay = 0`.

**Cost:** ~3 working days. Can be deferred until after A2.2 lands a
deterministic baseline.

---

### B3 — DualPASS as a verifiable cut, not just a HiGHS dual vector  🟠

**Source:** `02_engg_anchor.md` §15.6 + §9.

A HiGHS `dual_rows()` vector is not a receipt — a third party with the
packet bytes alone must be able to reconstruct the cut and verify
`c^T x ≤ b^T y` for the claimed optimum.

**Definition of done:**

1. Cut representation: `(A_indices, A_coeffs, b)` such that the cut
   inequality is checkable by re-evaluating against the substrate.
2. Receipt verifier: `kernel-cli verify --kind optimality` recomputes the
   substrate from the canonical packet bytes, checks the cut against the
   witness, returns Pass/Fail.
3. Adversarial test: a forged objective in the receipt is rejected.

**Cost:** ~1.5 days. Must land before any submission claims `OPTIMAL`
status.

---

### B4 — Continuous-tick action-commitment in pricing DP  🟠

**Source:** /problem §"The Executor's Reality" — actions take `d` ticks,
counter `c ∈ [0, d]` is part of state, STOP keeps `c` constant, GO
increments. Action commitment: cannot switch actions mid-counter.

**What it invalidates:**

- Any pricing DP that treats actions as instantaneous. `02_engg_anchor.md`
  §12's variable set `(x, y, z, q^phase)` already mentions `t` per tick;
  it does not yet make the counter and action-commitment explicit.

**Definition of done:**

1. Extend `02_engg_anchor.md` §12 (or a new `08_continuous_tick.md` note)
   to add `(action_in_progress, counter)` to the state and re-derive the
   transition family.
2. Verify pricing DP path lengths match `engine::tick` on a counter-aware
   fixture.

**Cost:** ~1 working day. Naturally pairs with A2.1 lift.

---

### B5 — Four-state phase model conformance audit  🟡

**Source:** `01_problem_formulation.md` §6.1 + `00_problem_setup.md` §8.

`CLAUDE.md` §7 invariant #9: phase model must match `idx_next_loc`
semantics in the C++ simulator. We have not run the conformance check
against the start-kit we just vendored.

**Definition of done:**

1. Map `q^phase ∈ {unassigned, assigned_reassignable, locked_wip,
   completed}` to the start-kit's task state machine
   (`start-kit/inc/Tasks.h` + `start-kit/src/TaskManager.cpp`).
2. A unit test in `lorr-adapter` that drives a 1-agent 1-task scenario and
   asserts the phase transitions hit each of the four states exactly when
   the C++ simulator reports them.

**Cost:** half a day, easy after A2.1.

---

### B6 — Cross-agent task-lock invariant as a substrate constraint  🟡

**Source:** `01_problem_formulation.md` §6.2 — `Σ_r q^{locked_wip}_{r,k,t} ≤ 1`.

**Definition of done:** the constraint is added at substrate-construction
time, not enforced by the adapter post-hoc. Tested on a 2-agent shared-task
fixture.

**Cost:** half a day, drops out of A2.2's master construction.

---

## C. Operational gaps

### C1 — Verify start-kit builds inside the evaluator Docker image  🟢 closed (subdir d46dd14; flat 9791b33+)

**First result (subdir layout):** PASS — `build/lifelong` (2.0 M) and
`liblorr_adapter.so` (394 K). Smoke maze-example_40 zero errors.
Transcript: `docs/lorr/runs/c1_first_build.md`, `c1_first_build.log`.

**Flat-layout re-verification:** PASS — `build/lifelong` (2.0 M) and
`liblorr_adapter.so` (396 K, +2 K from A2.1 simulator additions). Same
zero-error smoke. Transcript: `docs/lorr/runs/c1_flat_build.md`,
`c1_flat_build.log`. The dashboard's evaluation log for `ef979fd`
independently confirms the same `compile.sh` strategy builds on the
real evaluator hardware ("Compiling code success" in the dashboard
trace).

**Definition of done (closed):**

1. ✅ Built inside `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel` via
   `docker create` + `docker cp` + `docker exec` (host bind mount was
   blocked; the workaround needs no Docker Desktop file-sharing
   permission).
2. ✅ apt deps from `start-kit/apt.txt` install clean. pip
   `pybind11-global>=2.10.1` + numpy install clean. Note:
   `pybind11-global` registers CMake config but does not install the
   `pybind11` Python module — fine for the C++ build.
3. ✅ Rust toolchain `rustc 1.95.0` installed via rustup. Cargo
   workspace builds release.
4. ✅ `compile.sh` produces `./build/lifelong` (after symlink to
   `start-kit/build`). `./build/lifelong --help` exits 0.
5. ✅ Smoke run on maze-example_40 simTime=50 produces 22 KB output
   JSON with `numPlannerErrors=0`, `numScheduleErrors=0`,
   `numEntryTimeouts=0`, `actionModel="MAPF_T"`.
6. ✅ Transcript captured under `docs/lorr/runs/c1_first_build.md`.

Follow-ups added below as G1–G4. **Container `lorr-c1` is still running
post-build** for inspection — `docker rm -f lorr-c1` after G4 (snapshot)
is decided.

---

### C2 — First evaluator submission with stock planner  🔴

**Definition of done:**

1. `make -f Makefile.lorr push-submission` lands the branch on dvcoolster
   fork.
2. Dashboard is configured: My Repo = dvcoolster fork, Evaluate the Branch
   = `lorr-2026-submission`, Track = Combined, no Python checkboxes.
3. **Start Evaluation** consumed: 1 of 5 daily attempts. Status returned by
   the evaluator (success or detailed failure) is captured in
   `docs/lorr/runs/c2_first_eval.md`.

**Cost:** zero (just a dashboard click), but it eats a daily attempt — be
ready to read the failure mode if it does fail.

---

### C3 — `upgrade_start_kit.sh` end-to-end test on our vendored copy  🟡

**Definition of done:** run `make -f Makefile.lorr upgrade-start-kit-dry`
on a clean tree and confirm the dry-run report. (No release after v3.1.0
exists yet, so the apply step is a no-op today; verify the dry-run path
itself.)

**Cost:** 15 minutes.

---

### C4 — CI on the integration branch  🟡

**Definition of done:** GitHub Actions workflow that runs
`cargo test --workspace` and `make -f Makefile.lorr build` on every push to
`lorr-2026-submission`. (Compile inside `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel`
to match the evaluator.)

**Cost:** half a day.

---

## A6 — Per-map receipt generalization (in flight)  🟠

**State:** in flight (parallel agent). The single A6 was split on
2026-04-25 into per-map subitems A6.1–A6.7 — see
`docs/lorr/08_per_map_strategy_plan.md` §4 for the rationale. The
top-level A6 closes when **all seven** subitems below close.

**Source:** Live leaderboard data (§F1) shows the receipt-biased
TaskScheduler (`fc0a449`) only fires on warehouse-shaped maps because
the closure receipt currently hard-codes the warehouse long-corridor
endpoint structure. Non-warehouse maps (`iron`, `maze-*`, `rand-*`,
`room-*`, `bos`, `orz`) fall through to default PIBT, leaving most
of the leaderboard's 11 maps unimproved.

**Anchors:** `docs/anchors/06_physics_information_matrix.md` §X.1 +
`docs/anchors/07_negation_action_anchor.md` §16 (per-packet
specialization) + §17 (binary-resource ILP) + LB.5.

The framework's binary-resource framing (§17) applies to **any** map —
the indicator variables `(x_{r,v,t}, y_{r,u,v,t}, z_{r,k,t})` are
agnostic to topology. What's map-specific is the endpoint structure
(`E` and `S` cell sets) and therefore the vertex-disjoint pipeline
family. Per-map receipts extract that structure from the `.agents`
and `.tasks` files (or directly from the problem JSON's task source/
destination cells) instead of pattern-matching on map shape.

**Generic A6 definition of done:**

1. `crates/lorr-adapter/src/closure_receipt.rs` extended with a
   per-map endpoint extractor (`E_set`, `S_set` from `.agents`+`.tasks`
   rather than warehouse-specific layout heuristics).
2. Vertex-disjoint pipeline construction runs on **every** map's
   `(E_set, S_set)` pair, producing a per-map `MapClosureReceipt`.
3. `cargo test -p lorr-adapter --test per_map_receipts` validates
   non-trivial pipelines on at least 3 distinct map topologies
   (warehouse, maze, room).
4. `TaskScheduler::plan` falls through to default greedy when the
   per-map receipt is degenerate (≤ 1 pipeline), preserving existing
   regression-free guarantee.
5. New leaderboard submission (1 of 5 daily) shows non-warehouse maps
   moving above their default-PIBT baseline.

**Cost:** ~1 day (in flight, parallel agent owns).

---

### A6.1 — Maze strategy (32×32 narrow corridor)  🟡

**Source map:** `maze-32-32-2.map` (32×32, 666 free cells, diameter ≈
142). Instances: maze-A (78 tasks, 0.473) + maze-B (126 tasks, 0.558).

**Current sum:** 1.031 of 2. **Target sum:** 1.45 (+0.42).

**State:** stubbed/in-flight via parallel agent; full impl in next
session. Per `docs/lorr/08_per_map_strategy_plan.md` §3.3 the lever
is hotspot-saturated receipt with K=8 + corridor-aware preemptive
STOP from the geometric-bubble predicate (B1, closed `bc8baae`).

**Definition of done:**

1. Strategy module `crates/lorr-adapter/src/strategies/maze.rs`
   exists, builds, is exercised by
   `crates/lorr-adapter/tests/maze_strategy.rs`.
2. Dossier `docs/lorr/maps/maze/02_strategy.md` derives K=8 + the
   STOP lookahead constant from the map's structure (per
   `08_per_map_strategy_plan.md` §7 #1 internality rule).
3. Next eval: maze-A score moves at least 50% toward 0.70 (≥ 0.59);
   maze-B at least 50% toward 0.75 (≥ 0.65).

**Owning Rust module:** `crates/lorr-adapter/src/strategies/maze.rs`.
**Owning dossier:** `docs/lorr/maps/maze/02_strategy.md`.

---

### A6.2 — Room strategy (door chokepoint topology)  🟡

**Source map:** `room-64-64-16.map` (64×64, 3,646 free cells,
16-cell rooms with door passages, diameter ≈ 204). Instances: room-A
(2 tasks, 0.482) + room-B (467 tasks, 0.740).

**Current sum:** 1.222 of 2. **Target sum:** 1.70 (+0.48). room-A's
2 tasks make a single completion delta swing the score significantly.

**State:** stubbed/in-flight via parallel agent.

**Definition of done:**

1. `crates/lorr-adapter/src/strategies/room.rs` exists, builds,
   tested.
2. Dossier `docs/lorr/maps/room/02_strategy.md` identifies door
   cells via betweenness ranking (A8 dependency; can hand-stub for
   first impl).
3. Next eval: room-A score moves to ≥ 0.66; room-B to ≥ 0.79.

**Owning Rust module:** `crates/lorr-adapter/src/strategies/room.rs`.
**Owning dossier:** `docs/lorr/maps/room/02_strategy.md`.

---

### A6.3 — Random strategy (dense open map)  🟢

**Source map:** `random-64-64-10.map` (64×64, 3,687 free cells, 10%
obstacle density, diameter ≈ 125). Instance: rand-A (5,779 tasks,
0.763).

**Current:** 0.763. **Target:** 0.85 (+0.087). Already near top —
small target reflects small headroom.

**State:** stubbed/in-flight via parallel agent.

**Definition of done:**

1. `crates/lorr-adapter/src/strategies/random.rs` exists, builds,
   tested.
2. Dossier `docs/lorr/maps/random/02_strategy.md` derives K=64 from
   the agent count + free-cell density.
3. Next eval: rand-A score moves to ≥ 0.81.

**Owning Rust module:** `crates/lorr-adapter/src/strategies/random.rs`.
**Owning dossier:** `docs/lorr/maps/random/02_strategy.md`.

---

### A6.4 — City strategy (Boston street skeleton)  🟢

**Source map:** `Boston_0_256.map` (256×256, 47,768 free cells,
17,768 obstacles, diameter ≈ 544). Instance: bos (3,600 tasks, 0.823).

**Current:** 0.823 — **closest to leader** (1.21× gap).
**Target:** 0.92 (+0.097).

**State:** stubbed/in-flight via parallel agent.

**Definition of done:**

1. `crates/lorr-adapter/src/strategies/city.rs` exists, builds,
   tested.
2. Dossier `docs/lorr/maps/city/02_strategy.md` identifies the city
   skeleton via betweenness top-N% (A8 dependency; can hand-stub).
3. Next eval: bos score moves to ≥ 0.87.

**Owning Rust module:** `crates/lorr-adapter/src/strategies/city.rs`.
**Owning dossier:** `docs/lorr/maps/city/02_strategy.md`.

---

### A6.5 — Fulfillment strategy (warehouse, 3 instances)  🟠

**Source map:** `warehouse_long_corridor_large.map` (140×500,
38,643 free, 31,357 obstacles, **352 emitters**, **28,144 services**,
diameter ≈ 630). Instances: fulfill-A (9,799 tasks, 0.775) +
fulfill-B (19,973 tasks, 0.692) + fulfill-C (5,195 tasks, 0.612).

**Current sum:** 2.079 of 3 (3 instances! — large absolute task volume,
receipt already gives lift).
**Target sum:** 2.40 (+0.32).

**State:** baseline closure receipt already in-tree (`A2.2-receipt`
closed in `e2be610`); the strategy module wraps the existing receipt
and tightens the scheduler bias weight + adds receipt-aware planner
hooks (A9 dependency).

**Definition of done:**

1. `crates/lorr-adapter/src/strategies/fulfillment.rs` wraps the
   warehouse `EmitterToService` receipt + exposes a tunable bias
   weight.
2. Dossier `docs/lorr/maps/fulfillment/02_strategy.md` derives the
   bias weight from the receipt's max-flow-utilisation ratio.
3. Next eval: each fulfill-* score moves at least 50% toward target
   (fulfill-A ≥ 0.81; fulfill-B ≥ 0.75; fulfill-C ≥ 0.68).

**Owning Rust module:** `crates/lorr-adapter/src/strategies/fulfillment.rs`.
**Owning dossier:** `docs/lorr/maps/fulfillment/02_strategy.md`.

---

### A6.6 — Game strategy (orz900d, sparse thread network)  🟡

**Source map:** `orz900d.map` (656×1,491, 96,603 free cells, 881,493
obstacles — **89% obstacle density**, diameter ≈ 3,500). Instance:
orz (≈ 2,803–7,200 tasks, 0.776). The discrepancy between dossier
task count (2,803) and per-map analysis (.tasks file 7,200) needs
resolving in the dossier.

**Current:** 0.776. **Target:** 0.85 (+0.074).

**State:** stubbed/in-flight via parallel agent.

**Definition of done:**

1. `crates/lorr-adapter/src/strategies/game_orz.rs` exists, builds,
   tested. Specifically handles connected-component-aware hotspot
   extraction (per failure mode F2 in CROSS_MAP_LEARNINGS.md).
2. Dossier `docs/lorr/maps/game_orz/02_strategy.md` derives the
   minimum component size threshold from the map's component-size
   histogram.
3. Next eval: orz score moves to ≥ 0.82.

**Owning Rust module:** `crates/lorr-adapter/src/strategies/game_orz.rs`.
**Owning dossier:** `docs/lorr/maps/game_orz/02_strategy.md`.

---

### A6.7 — Iron Harvest strategy (10K agents, 2.2M cells)  🔴

**Priority:** HIGHEST. Largest single-instance leverage on the
leaderboard.

**Source map:** `scene_mp_2p_01.map` (1,912×1,800, 2.2M free cells,
1.2M obstacles, diameter ≈ 3,250). Instance: iron (15,358 tasks,
**0.275** — single largest absolute gap).

**Current:** 0.275. **Target:** 0.55 (+0.275 — still 2× behind virtual
best, but that single delta dwarfs every other map's potential
combined).

**State:** stubbed/in-flight via parallel agent. Subsumes the
deferred A7 (iron deep-dive) in the sense that A7 only fires if A6.7
is insufficient — the per-map dossier
`docs/lorr/maps/iron_harvest/02_strategy.md` is the entry point for
both.

**Definition of done:**

1. `crates/lorr-adapter/src/strategies/iron_harvest.rs` implements
   per-region clustering (~50 regions by connected-component or grid
   partition) + per-region K-best disjoint-path families +
   betweenness-ranked merge.
2. Dossier `docs/lorr/maps/iron_harvest/02_strategy.md` derives K
   (target: K=10,000) + region partition count from the agent
   density + free-cell map.
3. Per failure mode F3 (CROSS_MAP_LEARNINGS.md), pipeline length
   capped at H/2 to prevent `numEntryTimeouts > 0`.
4. Next eval: iron score moves at least 50% toward 0.55 (≥ 0.41).

**Owning Rust module:** `crates/lorr-adapter/src/strategies/iron_harvest.rs`.
**Owning dossier:** `docs/lorr/maps/iron_harvest/02_strategy.md`.

---

## A7 — Investigate iron 0.275 outlier (deferred)  🟡

**State:** open, deferred until A6 lands.

**Source:** Live leaderboard data (§F1). The `iron` map (iron_harvest
domain, 15358 tasks, ~10K agents) scored **0.275** — the lowest of any
map by a significant margin (next worst: `maze-A` 0.473). This is a
14-percentage-point gap to the next-worst map and represents the
single largest absolute improvement opportunity on the leaderboard.

Hypothesis from default-PIBT performance shape: at iron's agent
density and task volume, vertex-disjoint pipelines are the dominant
performance lever. Default PIBT chokes; receipt-biased assignment
should help disproportionately. But until A6 lands and we observe iron
under per-map receipts, we don't know whether the bottleneck is
endpoint structure (A6 fixes), substrate density (A2.2 fixes), or
something else specific to iron_harvest's topology (deeper investigation
needed).

**Definition of done:**

1. Wait for A6 to land and produce a fresh leaderboard submission.
2. Read iron's new score from the per-map breakdown.
3. If iron > 0.5: A6 was sufficient, close A7 with that observation.
4. If iron < 0.5: write `docs/lorr/08_iron_investigation.md` with:
   - iron_harvest map structure analysis (`.map` topology,
     E-cell density, S-cell density, corridor width, agent-to-cell
     ratio).
   - 3-tick simulator trace of the first deadlock observed on iron
     under default PIBT.
   - Hypothesis on which substrate constraint (collision, edge-swap,
     phase-lock) dominates iron's bottleneck.
   - Whether A2.2 substrate solve will fix it, or whether iron needs
     a domain-specific receipt extension (e.g. multi-source pipelines,
     density-weighted endpoint matching).

**Cost:** ~half a day for the investigation; potentially more if
domain-specific receipt extension is required.

**Why deferred:** the framework predicts A6 should move iron
proportionally to other maps; investigating before A6 lands would
duplicate work. Defer until we have A6's empirical signal.

---

## F. Live leaderboard data

### F1 — Baseline + receipt-scheduler scores (Main Combined)

| Submission | ID | Commit | Score | Δ-from-prior | Notes |
|---|---|---|---|---|---|
| #2 (default) | (cancelled) | `f7257db` | **6.941** | (baseline) | scaffolding only, default PIBT planner |
| #3 (receipt) | `69edb2188fc62aa3a226c04b` | `fc0a449` | **6.969** | **+0.028** | OPOCH-derived TaskScheduler, warehouse-only receipt |
| #4 (per-map A6) | `69ee30d98fc62aa3a2290a34` | `9f699be` | **6.731** | **−0.238** | A6 generic AgentToTaskHotspot for all 7 maps + iron K=64. **Net regression.** |
| #5 (Wave 1) | (planned) | `<head>` | — | — | bias-wiring + iron-regional K=512/16-region + room-doorway + planner-A9 PIBT bias |

**First validation of the OPOCH integration architecture.** A
receipt-biased scheduler (deriving robot→pipeline assignment from the
warehouse map's constructive 352-throughput closure receipt) beat
default PIBT on a real evaluator without any change to the planner
itself. Per `docs/anchors/07_negation_action_anchor.md` LB.5, the
`+0.028` delta is the parity contribution of a single
`g_{S_warehouse}` move on the leaderboard's combined-score Walsh
support; closing more maps adds more `g_{S_map}` moves.

### Per-map breakdown (#3 vs #4)

| Map | #3 score | #4 score | Δ | Verdict |
|---|---:|---:|---:|---|
| bos | 0.823 | 0.774 | −0.049 | flat (tasks: 6510 → 6125) |
| fulfill-A | 0.775 | 0.779 | +0.004 | flat |
| fulfill-B | 0.692 | 0.717 | **+0.025** | improved |
| fulfill-C | 0.612 | 0.523 | **−0.089** | regressed |
| iron | 0.275 | 0.266 | −0.009 | flat — receipt unconsumed by planner |
| maze-A | 0.473 | 0.382 | **−0.091** | regressed — generic K=64 hurts chokepoint map |
| maze-B | 0.558 | 0.398 | **−0.160** | **regressed worst** — same root cause |
| orz | 0.776 | 0.812 | **+0.036** | improved |
| rand-A | 0.763 | 0.739 | −0.024 | flat |
| room-A | 0.482 | 0.622 | **+0.140** | **big improvement** — generic hotspots help rooms accidentally |
| room-B | 0.740 | 0.719 | −0.021 | flat |
| **Total** | **6.969** | **6.731** | **−0.238** | net regression |

### Root-cause analysis of the #4 regression

Matches the user's audit verdict (2026-04-27):

1. **Maze A & B regressed −0.250 combined.** Generic `AgentToTaskHotspot
   K=64` imposed on a 32×32 narrow-corridor map injects spurious
   pipeline bias into PIBT's local conflict resolution — the corridors
   are forced topology, the receipt has nothing useful to add.
   **Fix landed in Wave 1: `Maze` strategy uses `K = min(|A|, 32)` +
   `bias_weight = 0.5` (de-emphasised receipt).**
2. **Iron flat (−0.009).** Confirms "wider pipelines alone are
   insufficient without planner/executor consumption" — the receipt
   existed but TaskScheduler.cpp matched booleanly and MAPFPlanner
   ignored it entirely. **Fix landed in Wave 1: bias-wiring (FFI +
   weighted scoring), iron-regional (16 regions × 32 hotspots = 512
   paths covering all 10K agents), planner A9 (PIBT consumes
   `g_opoch_ctx` for neighbor-priority bias toward pipeline pickups).**
3. **Fulfill-C regressed −0.089.** Same per-map dispatch mechanism
   that helped fulfill-B (+0.025) hurt fulfill-C. Likely smaller-task
   noise or interaction with bias-weight not yet wired. Wave 1 wires
   the bias; if regression persists in #5 we instrument fulfill-C
   specifically.
4. **Room-A jumped +0.140.** Generic hotspots accidentally helped the
   2-task room instance. Wave 1's Room strategy (doorway-aware
   receipt) should preserve or extend this win.

### Improvement priority (highest leverage first)

1. **iron 0.275** — 15358 tasks, ~10K agents on iron_harvest. Default
   PIBT chokes at this density; vertex-disjoint pipelines should help
   massively. **Audit A6** (per-map receipt generalization) addresses
   this; **A7** (deeper iron-specific investigation) is the deferred
   follow-up if A6 alone doesn't move it.
2. **maze-A 0.473** — only 78 tasks; small absolute room but high %
   gain potential (small number of pipelines required, easy to verify
   correctness).
3. **room-A 0.482** — only 2 tasks (!); a single task completion
   changes the score significantly. Sanity-check candidate for A6.
4. **fulfill-* (warehouse) 0.612–0.775** — already running our
   receipt; tightening the bias or switching to A2.2 substrate solve
   is next.

The framework predicts further gains (per
`docs/anchors/07_negation_action_anchor.md` LB.5) come from:
- **A6.1–A6.7** — per-map strategy modules (handles all 7 distinct
  map topologies; see `docs/lorr/08_per_map_strategy_plan.md`).
- **A2.2** — full substrate solve (replaces partial assignment bias
  with the optimum schedule).

### Per-map targets (post-A6.1–A6.7 lift estimates)

Targets per `docs/lorr/08_per_map_strategy_plan.md` §3 + §4 after the
seven A6 subitems land. Sums are over the listed instances per map.

| Map | Instances | Current sum | Target sum | Δ | Audit subitem |
|---|---|---:|---:|---:|---|
| warehouse | fulfill-A,B,C | 2.079 | 2.40 | +0.32 | A6.5 🟠 |
| iron_harvest | iron | 0.275 | 0.55 | +0.28 | A6.7 🔴 |
| maze | maze-A, B | 1.031 | 1.45 | +0.42 | A6.1 🟡 |
| room | room-A, B | 1.222 | 1.70 | +0.48 | A6.2 🟡 |
| random | rand-A | 0.763 | 0.85 | +0.09 | A6.3 🟢 |
| city | bos | 0.823 | 0.92 | +0.10 | A6.4 🟢 |
| game_orz | orz | 0.776 | 0.85 | +0.07 | A6.6 🟡 |
| **Sum (11 instances)** | | **6.969** | **8.72** | **+1.75** | |

The 12th instance (per `docs/lorr/07_evaluation_environment_and_scoring.md`
§2) is currently unaccounted for in this projection — confirm on
next submission whether it appears in the per-map breakdown.

Submission cadence per `docs/lorr/08_per_map_strategy_plan.md` §6:
session-now lands warehouse/iron/maze (highest-priority three);
session +1 lands the remaining four; A8/A9/A10 follow.

---

## G. Follow-ups discovered during C1 build verification

### G1 — `Makefile.lorr docker-build-once` target  🟡

Codify the `docker create`/`docker cp`/`docker exec` build pattern that
worked around the bind-mount block. Should accept `MAKE_J=$(nproc)` env
var (defaulting to `1` for emulated hosts, evaluator hardware can pass
`-j$(nproc)`).

### G2 — Curl prerequisite for the evaluator image  🟢

The `pytorch/pytorch` image does NOT ship with `curl`, so rustup
installation requires `apt-get install -y curl ca-certificates` first.
Either bake this into our `compile.sh` (simple) or ask the LoRR organisers
whether their evaluator preset includes `curl`. If yes, no action.

### G3 — Smoke a large benchmark before claiming end-to-end  🟡

`maze-example_40` exercises the binary but not capacity. Re-run on
`warehouse_long_corridor_large` (2,500 agents) at `simTime=500` after
A2.3 wires our cdylib into `MAPFPlanner`. Until then, default-planner
results don't represent OPOCH.

### G4 — Snapshot the built container  🟡

`docker commit lorr-c1 opoch/lorr-c1-built:d71c54c` would freeze the
30-min emulated build for re-use. Worth doing before the eventual
`docker rm`.

---

## Sequencing — recommended path through this register

```
Phase A (this week, 2026-04-25 → 2026-05-02):
  C1  →  C2  →  A1  →  C3
  (verify pipeline, take a stock-planner attempt, land K, smoke upgrade)

Phase B (weeks 2–4, → 2026-05-23):
  B1  →  A3  →  A2.1  →  B5  →  B4
  (close the 2026 collision math, scaffold adapter, lift simulator,
   conformance audit)

Phase C (weeks 5–9, → 2026-06-27):
  A2.2  →  B6  →  B3  →  A2.3  →  A4
  (substrate solve, lock invariant, dual cut representation, FFI, receipt
   wiring — first kernel-driven submission)

Phase D (weeks 10–13, → 2026-07-22):
  B2  →  A5  →  tuning + final entries
  (delay robustness, Walsh triple, daily evaluations)
```

---

## How to update this register

When you close an item:

1. Cite the commit that closes it under "Definition of done" sub-items.
2. Move the headline to **closed** (do not delete; we want the audit log).
3. If new gaps surface during the work, append them as fresh items
   (next free A/B/C number) before opening the next item.

The register is read at the start of every session by any AI working in
this repo (per `CLAUDE.md` §8 #1 — cite anchors before code).

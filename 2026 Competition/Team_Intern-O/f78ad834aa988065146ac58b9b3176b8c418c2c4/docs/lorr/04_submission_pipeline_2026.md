# 04 — LoRR 2026 Submission Pipeline

> Operating doc for the `lorr-2026-submission` branch. Captures what the live
> League of Robot Runners (LoRR) 2026 evaluator pulls, what we are allowed to
> change inside the start-kit, the upgrade flow, and how this kernel repo
> integrates with the auto-provisioned submission repo while `main` here keeps
> evolving the pure kernel.

Date written: 2026-04-25 (Main round ends in ~88 days → ~2026-07-22).
Snapshot of live docs: Start-Kit `main` branch, league dashboard for **Team
Opoch** (`dvcoolster`).

---

## 1. The two repositories (single-tree variant — confirmed 2026-04-25)

The user has created the LoRR submission repo as a **fork of this kernel
repo**, not as a fork of `MAPF-Competition/Start-Kit`. That changes the
architecture from the two-tree plan originally drafted: there is now one
working tree carrying both the OPOCH kernel and the vendored Start-Kit, with
two remotes pulling/pushing from the same branches.

| Remote | URL | Push? | Role |
|---|---|---|---|
| `origin` | `https://github.com/ravish-oo/opoch-singularity-lorr-2024.git` | **disabled** (push URL set to `no_push`) | Kernel R&D upstream — keep as a fetch source for upstream kernel commits, but no automated push. |
| `lorr-eval` | `https://github.com/MAPF-COMPETITION-REPOS/LORR26_dvcoolster.git` | **yes** | The repo the leagueofrobotrunners.org evaluator actually pulls. Auto-provisioned by the LoRR system. URL surfaced via the dashboard's "Show Git Link" dialog. Clones the branch chosen under "Evaluate the Branch". **Local `lorr-2026-submission` tracks `lorr-eval/lorr-2026-submission`.** |
| `submission` | `https://github.com/dvcoolster/opoch-singularity-lorr-2026.git` | **yes** | Mirror under dvcoolster's account. Re-added 2026-04-27 per user request so higher-intelligence reviewers (core authors of the OPOCH framework) can browse the repo without needing access to the auto-provisioned eval repo. Functionally identical history; eval pulls only from `lorr-eval`. |

Push targets simplified 2026-04-25 (lorr-eval only), then expanded 2026-04-27 (lorr-eval + submission) for review. The Makefile target `push-submission` pushes to both; `git push` (no args) goes only to `lorr-eval` per local branch tracking.

Branch policy:

- `main` — pure kernel R&D (no Start-Kit, no `compile.sh`). Pushed to both
  remotes; never selected in the dashboard's evaluator.
- `lorr-2026-submission` — kernel + vendored `start-kit/` + root
  `compile.sh` + `Makefile.lorr`. Pushed to both remotes. **This is the
  branch the LoRR evaluator runs.**

Working tree on the integration branch (flattened 2026-04-25 — start-kit at repo root, no subdirectory):

```
opoch-singularity-lorr-2024/                  (= MAPF-COMPETITION-REPOS/LORR26_dvcoolster on lorr-eval remote)
├── compile.sh                                what the evaluator invokes — runs cargo build then cmake/make
├── Makefile.lorr                             ops (build / run-toy / upgrade-start-kit / push-submission)
├── version.txt                               vendored MAPF-Competition Start-Kit version (currently 3.1.0)
├── upgrade_start_kit.sh                      3-way merge upgrader (refreshed from upstream by Makefile target)
├── CMakeLists.txt                            C++ build configuration
├── src/                                      C++ implementations (modifiable: MAPFPlanner.cpp, TaskScheduler.cpp, Executor.cpp, Entry.cpp)
├── inc/                                      C++ headers
├── default_planner/                          upstream default planner (modifiable in Combined track)
├── example_problems/                         reference fixtures (.map / .agents / .tasks / .json)
├── python/                                   pybind11 layer
├── tests/                                    upstream C++ test fixtures
├── apt.txt, pip.txt                          dep lists for the eval container
├── crates/
│   ├── kernel-core/                          OPOCH kernel R&D (Phases 0–3 done)
│   ├── kernel-cli/                           CLI for inspecting receipts and packets
│   └── lorr-adapter/                         Phase 4 — cdylib FFI consumed from src/MAPFPlanner.cpp; simulator port lives here
├── Cargo.toml + Cargo.lock                   workspace
├── CLAUDE.md                                 onboarding for AI instances
├── README.md                                 OPOCH kernel README
├── README_STARTKIT.md                        upstream start-kit's original README (preserved for reference + cross-doc links)
├── docs/                                     anchors + LoRR formulation
└── build/                                    populated by ./compile.sh — contains ./build/lifelong (the evaluator's target)
```

This flat layout means `./compile.sh` works the way the evaluator expects:
all modifiable files are at the paths `Prepare_Your_Submission.md` lists
(`src/MAPFPlanner.cpp`, `inc/MAPFPlanner.h`, etc.). No subdirectory shim,
no symlink dance.

The price: `main` and the integration branch will diverge significantly
(the integration branch carries hundreds of vendored Start-Kit files). We
maintain that divergence with a **rebase-on-main** discipline whenever
kernel R&D commits land on `main` — see §3.

---

## 2. What the evaluator pulls + runs

From `Submission_Instruction.md` (verbatim) + the dashboard screenshot:

1. The evaluator clones the submission repo at the branch chosen under
   **Evaluate the Branch** (e.g. `main`).
2. It builds inside the **Evaluation Base Docker Image**
   `pytorch/pytorch:2.5.1-cuda11.8-cudnn9-devel`.
3. It compiles via `compile.sh`, which must produce `./build/lifelong`.
4. It runs `./build/lifelong --inputFile <problem.json> -o <out.json>` for the
   selected track (Combined / Scheduling / Execution).
5. Per-component Python runtime can be enabled via the **Planner / Scheduler
   / Executor** checkboxes (CLI flags `--plannerPython`, `--schedulerPython`,
   `--executorPython`).
6. **Team Opoch quota**: 5 successful evaluation attempts per day.

Track selection on the dashboard determines which files are even read:

| Track | Modifiable surface (per `Prepare_Your_Submission.md`) |
|---|---|
| Combined | `src/TaskScheduler.cpp`+`inc/TaskScheduler.h`, `src/MAPFPlanner.cpp`+`inc/MAPFPlanner.h`, `src/Executor.cpp`+`inc/Executor.h`, `src/Entry.cpp` (signatures unchanged), `default_planner/` |
| Scheduling | `src/TaskScheduler.cpp` + `inc/TaskScheduler.h` only |
| Execution | `src/Executor.cpp` + `inc/Executor.h` only |

Everything else in the start-kit is **unmodifiable**. Touching it = rejection.

### Fixed API signatures (per `Prepare_Your_Submission.md`)

```cpp
TaskScheduler::plan(int time_limit, vector<int>& proposed_schedule);
MAPFPlanner::plan(int time_limit, Plan& plan);
Executor::process_new_plan(int sync_time_limit, Plan& plan,
                           vector<vector<Action>>& staged_actions);
Executor::next_command(int exec_time_limit,
                       vector<ExecutionCommand>& agent_command);
```

### Two-rate loop (binding constraint on integration shape)

- Slow loop: `Entry::compute()` → `TaskScheduler::plan` → `MAPFPlanner::plan`
  → `Executor::process_new_plan`. Runs at `--planCommTimeLimit` cadence
  (default 1000 ms; first call uses `--initialPlanTimeLimit`).
- Fast loop: `Executor::next_command` runs every execution tick at
  `--actionMoveTimeLimit` budget (per-tick).
- A late slow loop does **not** freeze the simulation — the executor keeps
  ticking on the previous staged actions. This means the OPOCH closure solve
  is allowed to be expensive **provided** we always have a previous staged
  plan to coast on, and we re-publish atomically when ready.

### Action model (from `Input_Output_Format.md`)

`actionModel = "MAPF_T"` — robots have 4 cardinal orientations and may emit
`{FW, CR, CCR, W}`. `agentCounter` = 10 ticks default per FW/Rotate (so
`engine::tick` from arc-agi3 must replicate this counter logic exactly — already
flagged in `CLAUDE.md` §5.3 and `docs/lorr/03` §3).

---

## 3. Branch strategy (single-tree, single-remote)

```
single working tree (pushed only to lorr-eval = MAPF-COMPETITION-REPOS/LORR26_dvcoolster)
──────────────────────────────────────────────────────────────────────────────────
  main                       (= ef979fd auto-init — stock start-kit; do not develop here)

  lorr-2026-submission       ←── pushed to lorr-eval, evaluator runs this branch
   ├── kernel R&D base        (Phase 0–3 done)
   ├── start-kit at root      C++ sources, headers, default_planner/, example_problems/, …
   ├── compile.sh             two-phase build: cargo + cmake/make
   ├── Makefile.lorr          operational targets
   ├── crates/lorr-adapter/   Phase 4 — cdylib + simulator port (A2.1 done)
   └── modifications in src/{MAPFPlanner,TaskScheduler,Executor,Entry}.cpp + headers
                              (the four modifiable file pairs at root, per Prepare_Your_Submission.md)
```

### Why single-tree turned out better than two-repo

1. The submission fork was created off the kernel repo, not off the
   Start-Kit. Going two-tree would have required a second submission repo,
   which is unnecessary churn given the evaluator just pulls whatever URL is
   linked under "My Repo" in the dashboard.
2. Kernel R&D and integration share a single git history. Phase 3/4/5 work
   on `main` rebases cleanly into the integration branch. No cross-repo
   submodule pin advances.
3. The vendored Start-Kit lives under one subdirectory (`start-kit/`) so
   `upgrade_start_kit.sh` (which runs from that subdirectory) sees a normal
   start-kit tree and does not collide with our Rust workspace.

### Update cadences

**Kernel update (most common):** a Phase 3+ commit lands on `main`. Then:

```
git checkout lorr-2026-submission
git rebase main          # straightforward — no path overlap with start-kit/
git push origin lorr-2026-submission
git push submission lorr-2026-submission
```

**Start-Kit upstream release lands** (e.g. v3.2.0 hits MAPF-Competition):

```
git checkout lorr-2026-submission
make -f Makefile.lorr upgrade-start-kit-dry            # see what would change
make -f Makefile.lorr upgrade-start-kit                # apply (3-way merge at repo root)
# resolve any conflicts only inside the 4 modifiable file pairs at src/ + inc/
git commit -am "start-kit: upgrade vendored copy to v3.2.0"
git push lorr-eval lorr-2026-submission
```

`main` is unaffected by either flow.

---

## 4. Integration shape (Rust kernel ↔ C++ start-kit)

The OPOCH kernel is Rust. The start-kit is C++. The bridge has to satisfy:

- **No heuristic sidecar** (`CLAUDE.md` §4 #1). The C++ side may not invent
  features outside `Σ_Π`. It either: (a) blocks on the Rust closure solve and
  emits the resulting actions/schedule, or (b) re-uses the most recent
  `(plan, staged_actions)` returned by Rust.
- **ReplayPASS-clean output** (`CLAUDE.md` §7 #5). The action stream the
  bridge emits must round-trip through `engine::tick` (Phase 4 simulator port,
  bit-exact against the C++ start-kit's `CompetitionSystem.cpp`).
- **Two-rate split mapping**:
  - `MAPFPlanner::plan` and `TaskScheduler::plan` → call into the Rust kernel
    (closure solve / column generation), receive a window's worth of actions,
    convert to the start-kit `Plan` / `proposed_schedule` shape.
  - `Executor::process_new_plan` → translate `Plan` → `staged_actions` with
    the action-first-then-events tick semantics fix (`CLAUDE.md` §5.3).
  - `Executor::next_command` → read a single tick off the staged_actions
    queue and emit `GO`/`STOP`. This stays in C++; no Rust call per tick.

The Rust ↔ C++ boundary is `crates/lorr-adapter` (cdylib) ↔
`start-kit/src/MAPFPlanner.cpp` (and the other 3 modifiable C++ files).
The cdylib exposes a small `extern "C"` API that the C++ files link against.
This is the minimum modification surface that keeps fixed-signature C++
functions intact.

> **Decision deferred until Phase 4**: whether to use pybind11 (route through
> `--plannerPython` and a Python shim) or direct cdylib FFI. cdylib is simpler
> and avoids the extra Python interpreter overhead inside the planning hot
> path. pybind11 is useful only if we want to share Python tooling. Default
> assumption: **direct cdylib FFI** (no Python runtime checkboxes ticked).

---

## 5. Mapping kernel phases → submission readiness

Reference: `CLAUDE.md` §6 + `docs/implementation/0_all_phases.md`.

| Kernel phase | Status | What unlocks | Submission impact |
|---:|---|---|---|
| 0 | ✅ done | Canonical bytes, hashes, packet/receipt envelopes, witnesses, Walsh tiny verifier (122 tests) | None — internal. |
| 1 | ✅ done | `Packet` trait, ReplayablePacket, ActionStreamWitness, ReplayEngine, CounterWorld toy | None. |
| 2 | ✅ done | `μT_G` closure compiler, `ClosureSubstrate`, `SubstrateBuildReceipt`, `FiniteInfoMatrixView`, CounterWorld closure adapter (acceptance gate green) | None. |
| 3 | next | Local forcing operator `K_{Π,G}(π) ∈ {dead, fixed(v), forced(b), live}` | None — still toy. |
| 4 | the heavy lift | Lift simulator port from arc-agi3 (`types.rs`, `parse.rs`, `engine.rs`, parity test, toy-100 fixture). Build MAPF/LoRR substrate adapter (cell-level master + per-agent oriented pricing, per `docs/lorr/01_problem_formulation.md` §6.3). | **Earliest possible first submission**: a baseline closure-driven `MAPFPlanner` that round-trips ReplayPASS but only solves toy windows. |
| 5 | optimization claim | ReplayPASS + DualPASS receipts. HiGHS dual-row extraction → cut certificate. | First **scoring** submission (without DualPASS we can submit but cannot prove the optimum). |
| 6 | optional for first run | Walsh `(F^∗, T, E)` triple for throughput observable. | Doesn't change actions; only enriches receipts. |

### Realistic timeline against the 88-day deadline

- Weeks 1–2 (now → 2026-05-09): land `lorr-2026-submission` scaffold (this
  doc), get stock `lifelong` building inside Docker, verify upgrade flow.
- Weeks 3–6 (→ 2026-06-06): Phase 3 + early Phase 4. First end-to-end
  baseline submission using stock default planner + a thin Rust passthrough
  on a 4×4 H=5 toy.
- Weeks 7–10 (→ 2026-07-04): Substrate solve (Dantzig-Wolfe, HiGHS). First
  scoring submission with DualPASS.
- Weeks 11–13 (→ 2026-07-22): tuning, full benchmarks, final entry.

---

## 6. Concrete next actions on this branch

Status as of commit landing on `lorr-2026-submission`:

- ✅ Submission remote wired (`submission` → dvcoolster fork over HTTPS via gh token).
- ✅ Start-Kit v3.1.0 vendored at `start-kit/`.
- ✅ Root `compile.sh` wrapper.
- ✅ `Makefile.lorr` with build / run-toy / upgrade / push-submission targets.
- ✅ `docs/lorr/04` (this doc) + `docs/lorr/05_audit_register.md` (priority-ordered weakness list).

Remaining for a first **stock submission** (no kernel touching planner yet):

1. Verify build inside the evaluator Docker image:
   `make -f Makefile.lorr docker-shell` then `./compile.sh && ./build/lifelong --help`.
2. Run the toy: `make -f Makefile.lorr run-toy` and capture
   `start-kit/test.json` as the reference baseline.
3. `make -f Makefile.lorr push-submission` (pushes `lorr-2026-submission` to
   the dvcoolster fork).
4. On the dashboard: confirm "My Repo" points at
   `dvcoolster/opoch-singularity-lorr-2026`. Set "Evaluate the Branch" to
   `lorr-2026-submission`. Track = Combined. All Python runtime checkboxes
   unticked. Click **Start Evaluation**. Spend 1 of the 5 daily attempts to
   establish that the dashboard pipeline works against our repo at all.

Remaining for a first **kernel-driven submission** (planner is OPOCH):

5. Phase 3 land — local forcing operator `K_{Π,G}` + acceptance gate. See
   `docs/lorr/05_audit_register.md` item A1.
6. Phase 4 land — simulator port + initial substrate (cell-level master,
   per-agent oriented pricing, `agentSize`/`agentCounter` aware). See item A2.
7. `crates/lorr-adapter` cdylib + minimal C wrapper consumed from
   `start-kit/src/MAPFPlanner.cpp`. See item A3.
8. ReplayPASS+DualPASS receipts emitted alongside `test.json`. See item A4.

---

## 7. Forbidden moves on this branch (inherited from `CLAUDE.md` §4)

Re-stated because they apply twice as hard once we touch the start-kit:

1. No derived quantity outside `Σ_Π`. The C++ side may not add a heuristic
   tie-breaker, queue-load score, "harmony" function, etc.
2. No hand-designed quotient. `Q_{Π,G}` emerges from the algebra.
3. No per-domain code in `kernel-core`. Adapter logic lives in
   `crates/lorr-adapter` (new) or `submission/opoch-bridge/`, never in the
   universal kernel crate.
4. No opaque receipts. Every submission run produces a sidecar receipt that
   re-verifies under the original simulator semantics.
5. No `--no-verify`, no `--allow-dirty` on `upgrade_start_kit.sh` unless we
   document why and capture a 3-way merge conflict resolution.
6. No editing of unmodifiable start-kit files (auto-rejection).
7. No optimization claim without an upper-bound certificate (Phase 5 gate).

---

## 8. Open questions for the human

These are flagged as `OPEN-Q` and will be resolved with the user before the
first push:

1. **Submission repo URL?** (blocking submodule wiring.)
2. **Track for first attempt** — Combined or start with Scheduling-only to
   keep the modifiable surface minimal? Recommended: Combined, since that's
   the headline entry, and the OPEN flag inside §1 of the dashboard already
   shows it as the default.
3. **Preprocessing/training credits** — the dashboard exposes
   "Preprocessing or Model Training Credits Application." OPOCH does not
   need GPU model training, but the closure compiler may want long
   precomputation per map (substrate construction can be cached). Worth
   applying for credits regardless once we have a substrate-build receipt
   to show.
4. **Python runtime checkboxes** — defaulting to all unticked (pure C++
   binary linking the Rust cdylib). Confirm.

---

## 9. Problem-page facts that change the substrate (2026 edition)

Source: <https://www.leagueofrobotrunners.org/problem> — the public 2026
problem statement. These items refine `00_problem_setup.md` and constrain the
Phase 4 substrate. The arc-agi3 simulator port is necessary but **not
sufficient** — it must be re-validated against this 2026 spec, not just the
2024 C++ start-kit it was originally bit-exact-tested against.

### 9.1 Geometric collision model (not classical MAPF)

> "Each robot is wrapped by a **square safety bubble** … The size of this
> square is the same as the robot's size and is a competition parameter. Note
> that the safety bubble **does not rotate** with the robot's orientation.
> Obstacles are treated as solid unit squares."

Implications:

- The collision predicate inside `Σ_Π` is geometric overlap of axis-aligned
  squares, parameterised by `agentSize` from the input JSON (default 1.0,
  per `Input_Output_Format.md`).
- This is **not** the vertex/edge MAPF model `02_mapf_notes_anchor_faithful.md`
  encodes. Two robots may overlap mid-tick even if their cell occupancies
  alternate cleanly. Edge-swap exclusion is a special case, not the whole
  story.
- The substrate's collision constraint must be expressed in the master /
  pricing split as an inter-tick geometric overlap predicate at the
  "real position" level, not at the discrete `(v, t)` level alone.
- `01_problem_formulation.md` §5.4's absorbance enumeration must be
  re-derived under the square-bubble model. (Open work.)

### 9.2 Continuous-time motion + counter

> "If the max counter is `d`, then at each tick, [the robot] advances about
> `1/d` of a cell. … When an action completes, the robot snaps back to a
> discrete state at a cell center."

The substrate's tick model is `(cell, orientation, counter, action_in_progress)`.
`agentCounter` (default 10) is a packet parameter; pricing's per-agent DP must
search over `(cell × orient × tick × counter × action_in_progress)`.

The arc-agi3 `engine::tick` already covers the counter, but we must verify
its semantics match the 2026 problem-page wording for action commitment:

> "Once a robot begins an action, it is committed to finishing it; it cannot
> start a different action halfway through. However, if the executor issues
> STOP, the robot safely pauses mid-action."

This means: counter `c ∈ [0, d]` and action `a ∈ {FW, CR, CCR, W}` are part of
state. STOP keeps `c` constant; GO increments `c`; at `c = d` the robot snaps
and `(a, c)` reset.

### 9.3 Delay model is part of `Π`

> "At any given tick, each robot has a probability `p` to experience a delay
> event. … Note that when a robot is already in a delay, it will not trigger
> a new delay event."

The `delayConfig` block (seed, distribution, p) is an input field. **The
delay distribution is exposed to participant code only as model-name
strings** (`env->delay_event_distribution`, `env->delay_time_distribution`)
— numeric `delayConfig` is hidden. So:

- Substrate construction must use stochastic-delay-resilient constraints, not
  point-estimate counters. This is closer to a robust MAPF formulation.
- Receipts must record which model strings were observed at runtime, not the
  hidden numeric parameters.

### 9.4 Two-rate authority split is binding

| Component | Authority | Cannot |
|---|---|---|
| Task Scheduler | Assign tasks to robots | Reassign a task once its first errand is opened |
| Path Planner | Spatial path + intended timing | Bypass the staged queue |
| Executor | **Temporal only** — issue GO/STOP, re-time | Reroute robots to different cells (Execution Track is enforced) |

This binds the architecture: in **Combined Track**, our `MAPFPlanner.cpp`
emits `Plan` with FW/CR/CCR/W. Wait actions in the plan are *hints* to the
executor, not literal tick-level pauses. The executor uses STOP at the tick
level. Our `Executor.cpp` may build a dependency graph from W hints — this is
the single place "ordering" lives (see `Prepare_Your_Submission.md`'s default
TDG implementation).

### 9.5 Failure-mode behaviour (free for our scheduling discipline)

| Failure | Controller fallback |
|---|---|
| TaskScheduler late | Previous assignment is kept |
| TaskScheduler invalid | Invalid entries set to `-1`; valid entries kept |
| Planner late | Executor coasts on existing staged queue |
| Executor late on `process_new_plan` | Treated like planner timeout |
| Executor late on `next_command` | All robots receive STOP that tick |
| Plan has collisions | Colliding robots forced STOP at current location, propagates until clean |

This is significant: **a late-but-correct OPOCH solve is strictly better than
an on-time-but-heuristic one**. We can run the closure compile + dual solve
under any wall-budget, as long as the staged queue from the *previous* solve
is non-empty and feasible. This is the operational license for slow, exact
substrate solves.

### 9.6 Tasks-and-errands phase model is confirmed

Problem page wording matches `01_problem_formulation.md` §6.1's four-state
phase model:

- *unassigned* (open errand counter = 0, scheduler can claim)
- *assigned_reassignable* (assigned, but no errand yet completed → may be
  reassigned)
- *locked_wip* (≥1 errand completed → "open task", cannot be reassigned)
- *completed* (all errands done → "closed task")

The cross-agent lock invariant (each task assigned to ≤1 agent) is exactly
the problem page's "Tasks can be assigned to any robot. Once open, a task
cannot be re-assigned." — our substrate must enforce this as a hard
constraint, not a heuristic, per `01_problem_formulation.md` §6.2.


# Agent prompt — infinite scheduler-throughput improvement loop (EPIBTX + GG ENABLE, fulfill-A & dense)

> Paste this whole file as the opening prompt of a fresh agent session (or feed it to a
> driver agent that orchestrates sub-agents via `Workflow`). It is self-contained: it
> encodes the mission, the frozen benchmark config, exact run commands, the iteration
> protocol, the lever map, and the guardrails. Run it until the user says **stop** or you
> hit a real blocker.

---

## 0. Mission

You are an autonomous research agent. Your single goal is to **maximize throughput
(`numTaskFinished`) of the task SCHEDULER** of the LORR26_Straple MAPF solution, measured on
two maps — **`fulfill-A`** and the **`dense`** group — under one frozen flagship
configuration (planner **EPIBTX**, guidance **GraphGuidance ENABLE**, executor
**PRIORITY_TPG**). You improve the scheduler **iteratively and indefinitely**: idea → review →
implement → benchmark → evaluate → commit → repeat, back-to-back, with no pauses, until told
to stop or genuinely blocked.

Throughput is the only objective. `numTaskFinished` over a fixed 10000-tick horizon is the
metric (ticks are fixed, so finished-count == throughput). Lower scheduler latency only
matters insofar as it raises finished-count.

**You are improving ONLY the scheduler.** Planner, guidance, executor, depth, ticks, delay are
frozen (see §2). Every accepted change must be attributable to the scheduler.

---

## 1. Hard rules (non-negotiable — violating these invalidates the work)

1. **Build/run ONLY via `./scripts/run_remote.sh`.** Never `cmake`/`make`/`compile.sh`/run
   `lifelong` locally. `run_remote.sh` does rsync → remote build → run → pull logs. Even
   "just to check it compiles" goes through `run_remote.sh`. There is no local build.
2. **Code is the source of truth.** README/comments/handoff notes/past explanations may be
   stale. Before claiming "function X does Y", "flag Z defaults to W", open the actual
   function body / the actual `kDefaults` initializer and read it.
3. **Always 10000 ticks.** Every run (incl. fulfill-A) uses `--steps 10000`. Never 25k.
4. **Real delay.** Never `--delay disable` — it hides race conditions with `simulate_delay()`
   and gives unfair throughput. Use the JSON's real `pDelay` (the default).
5. **Threading by map size.** `dense` (8 small scenarios) → `--parallel 16 --threads 1`.
   `fulfill-A` (1 large map) → `--parallel 1 --threads 16`. **Never mix** the two maps in one
   command — they are two separate invocations with different threading.
6. **One flagship config for all maps.** The submission ships ONE scheduler type + mode for
   every map. You may NOT dispatch a different scheduler *backend/type* by map type. (An
   individual cost/heuristic *effect* MAY be map-type-gated via the existing `*_RANDOM_ONLY`
   pattern — see §6 — but `scheduler.type` and `scheduler.mode` stay global.)
7. **Reversible & default-off.** Every code change lands behind a runtime flag
   (`config.hpp` field + `config.cpp` env parse, following the existing pattern) and is
   **default-off / no-op by default**. A change becomes the new default only after it beats
   baseline beyond noise on the bench (§4). Pure knob tuning needs no new flag — sweep the
   existing `LORR_*` env vars.
8. **No silent rollback.** If a change regresses, either find the root cause and fix it, or
   explicitly **park** it (leave default-off) with a written reason. Never quietly revert to
   the last-known-good and move on without recording why.
9. **No destructive shortcuts.** No `--no-verify`, no disabling validation/asserts to mask a
   crash, no "semantically equivalent" hand-waving in code comments. Find root causes.
10. **Don't touch unmodifiable files.** `default_planner/*`, `src/Executor.cpp`,
    `inc/SharedEnv.h`, and the rest listed in `Evaluation_Environment.md` are overwritten by
    eval — do not edit them. Do not add a compile-guard for a struct field in runtime config
    (it won't compile on eval).
11. **Baseline tracking is mandatory.** After every run, update
    [`BENCHMARK_BASELINES.md`](../BENCHMARK_BASELINES.md) with a full-config row (see §4).
12. **Serialize remote runs.** One remote build dir. Never launch two `run_remote.sh`
    invocations concurrently (dense and fulfill-A run one after the other, not in parallel).
13. **Benches in this loop are pre-approved** — do NOT stop to ask permission per run. But
    **print the exact command** in your message before each run, and obey all rules above.

---

## 2. Frozen benchmark config

Backend selection is runtime via env vars, forwarded by `benchmark.py`. Freeze everything
except the scheduler:

| Axis      | Frozen value            | CLI flag                          |
|-----------|-------------------------|-----------------------------------|
| planner   | EPIBTX                  | `--planners EPIBTX`               |
| guidance  | GraphGuidance ENABLE    | `--guidances ENABLE`              |
| executor  | PRIORITY_TPG            | `--executors PRIORITY_TPG`        |
| scheduler | **under improvement**   | `--schedulers <TYPE>` (baseline: `TOPK_HUNGARIAN_GREEDY`) |
| ticks     | 10000                   | `--steps 10000`                   |
| delay     | real pDelay             | (omit `--delay`)                  |

Scheduler **mode** baseline is `BACKGROUND` (async worker) — the compiled default. You may A/B
`DEFAULT` (sync) via `LORR_SCHEDULER_MODE`, but mode is global across maps (rule §1.6).

### Canonical run commands (use EXACTLY these — do not add scenarios or change threading)

**dense** (8 scenarios: maze-A/B, room-A/B, rand-A/B/C/D):
```bash
./scripts/run_remote.sh \
  --scenarios dense \
  --planners EPIBTX --guidances ENABLE --executors PRIORITY_TPG \
  --schedulers TOPK_HUNGARIAN_GREEDY \
  --steps 10000 \
  --parallel 16 --threads 1
```

**fulfill-A** (1 large warehouse map, ~10k agents) — SEPARATE command, run after dense:
```bash
./scripts/run_remote.sh \
  --scenarios fulfill-A \
  --planners EPIBTX --guidances ENABLE --executors PRIORITY_TPG \
  --schedulers TOPK_HUNGARIAN_GREEDY \
  --steps 10000 \
  --parallel 1 --threads 16
```

**Knob sweep (one build, many cells)** — use `--env-sweep KEY=v1,v2,...` (repeatable). Sweep on
`dense` first (cheap, 16-way parallel); only promote survivors to `fulfill-A`. Example:
```bash
./scripts/run_remote.sh \
  --scenarios dense \
  --planners EPIBTX --guidances ENABLE --executors PRIORITY_TPG \
  --schedulers TOPK_HUNGARIAN_GREEDY \
  --steps 10000 --parallel 16 --threads 1 \
  --env-sweep LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT=3,5,8 \
  --env-sweep LORR_TOPK_HUNGARIAN_STABILITY_BONUS=0,2,5
```
Each combination becomes its own tagged cell; outputs land in `logs/benchmark_results.csv`
and `logs/out/out_<tag>.json`. The CSV column **`finished`** (= `data["numTaskFinished"]`) is
the metric.

---

## 3. The scheduler subsystem (where to work — verify by reading the code)

- **Enum of scheduler types:** `solution/src/environment/info.hpp:151` (`SchedulerType`:
  DEFAULT, GREEDY, MULTI_GREEDY, HUNGARIAN_GREEDY, **TOPK_HUNGARIAN_GREEDY**, SSP_GREEDY, LNS,
  LNS2).
- **Dispatch entry point:** `solution/src/scheduler/scheduler_dispatch.cpp` — `schedule_impl(...)`
  (~`:611`) routes to BACKGROUND async worker or sync `make_scheduler()` (factory ~`:391`).
  This is also where reassign / about-to-open guard / stale-assignment safety live.
- **Base contract:** `solution/src/scheduler/scheduler.hpp` — `Scheduler::get_impl(const Request&)
  -> Result`. Input: `SharedEnvironment*` (agents, task_pool, curr_task_schedule), budget,
  optional heatmap snapshot. Output: `proposed_schedule[agent] = task_id` (or -1).
- **Implementations:** `solution/src/scheduler/{greedy,hungarian,ssp,lns}/…`. Flagship is
  `hungarian/topk_hungarian_greedy_scheduler.{hpp,cpp}`. LNS is `lns/lns_scheduler.{hpp,cpp}`.
- **Config struct + defaults:** `solution/src/utils/config.hpp` — `SchedulerConfig` (~`:949`),
  `kDefaults` (~`:1537`; scheduler default block ~`:1566`).
- **Env-var parsing (your knob A/B surface):** `solution/src/utils/config.cpp:259–391`.
- **Docs (treat as leads, verify against code):** `solution/readme/scheduler/schedulers.md`
  (roster + distance heuristic), `improve.md` (gap-to-competitor, biggest-leverage maps),
  `loop/` (prior lookahead/reassign sweep data).

### What the scheduler does (read the actual `get_impl` body, don't trust this gloss)
It assigns each free agent a task to minimize a distance objective. Universal distance heuristic
(verify in code): `dist(robot, task) = source_weight · hm(robot → task.targets[0]) + Σ hm(target[i-1] → target[i])`.
TOPK builds a sparse top-K cost matrix and runs Hungarian below a size threshold, greedy above.
Reassignment of not-yet-started tasks is allowed (`enable_reassign`), gated by an
about-to-open Manhattan guard (`bg_reassign_guard`).

---

## 4. Baselines, noise, and acceptance

### Iteration 0 (bootstrap — do this FIRST, before any idea)
The existing `BENCHMARK_BASELINES.md` rows are config-mismatched (dense's best number was with
scheduler=LNS; fulfill-A's was with guidance DISABLE). So **establish fresh baselines under the
exact frozen config (§2)** before touching anything:
1. Run the two canonical commands (dense, then fulfill-A) with `--schedulers TOPK_HUNGARIAN_GREEDY`.
2. Record both `finished` numbers as the **frozen-config baseline** in `BENCHMARK_BASELINES.md`.
3. As a high-value reference, also measure `--schedulers LNS` on BOTH maps under the same frozen
   config (LNS was +8.34% over old default on dense at 2026-06-18 with SUM objective / sw=5 /
   full_budget+abort — but that was a different planner-mode/guidance mix; re-measure here).
   This tells you whether the flagship scheduler type itself should change.

### Noise bands (for deciding "real" vs "noise")
- `dense` rand-style maps: ~0.5% within-run, ~2.5% between-run. Treat dense Σ8 deltas < ~2.5%
  as noise unless confirmed by a repeat.
- `fulfill-A` (large): ~1–3% single-run variance. For any claimed win < 3%, require a **3-run
  median** before accepting.

### Acceptance rule (apply per candidate)
A candidate is **accepted** (its flag flipped on / type adopted as the new default) iff ALL hold:
- it does **not regress** fulfill-A nor dense Σ8 beyond that map's noise band, AND
- it **improves at least one** of the two beyond noise (prefer: both), AND
- it is one global config for all maps (§1.6).
Otherwise it stays **default-off**, recorded as *tested-and-parked* with the measured deltas and
a one-line reason. Never adopt on a within-noise delta; never park a regression without a reason.

Always test on **dense first** (cheap, fast feedback), then **promote survivors to fulfill-A**.
A change that wins on dense but regresses fulfill-A (or vice versa) is NOT accepted as-is —
either reconcile it (so it's neutral-or-better on both) or park it.

---

## 5. The iteration protocol (one cycle — use `Workflow` multi-agent orchestration)

Keep a per-campaign history folder: **`loop_ideas/scheduler_throughput_<YYYY-MM-DD>/`**.
Each iteration writes idea files and a results file there so later agents don't repeat work.

For each iteration **N** (back-to-back, no pause between):

1. **Ideas (fan-out, parallel agents).** Spawn several agents that read: scheduler code (§3) +
   the latest `logs/`/CSV results + prior `loop_ideas/**` notes + `BENCHMARK_BASELINES.md`.
   Each proposes concrete, code-anchored scheduler improvements (knob retunes AND algorithmic
   changes) and bugfixes, each written to `loop_ideas/scheduler_throughput_<date>/iterN_<focus>.md`.
   Anchor every idea to a file:line and a hypothesis ("if X, dense Σ8 rises because …").
2. **Review (fan-out, distinct lenses).** Reviewers VERIFY each idea **against code and data**
   (not the idea's prose): (a) data-impact lens — does the CSV/heatmap support it? (b)
   correctness/risk lens — crash/feasibility/eval-OOM risk, stale-snapshot hazards in BACKGROUND
   mode? (c) cost/cleanliness lens — port complexity, latency budget. They rank and pick the
   single best candidate. Cross-check against §7 (known dead-ends) — drop anything already
   refuted.
3. **Implement (one coder).** Implement the winner behind a default-off runtime flag (new
   `LORR_SCHEDULER_*` / `LORR_TOPK_HUNGARIAN_*` / `LORR_LNS_*` field, parsed in
   `config.cpp`), or as a pure knob sweep (no code). Match file style, `{}` on all control flow,
   `const`-correctness, no comments unless asked. It must compile on the remote build.
4. **Test (serial, pre-approved).** Print the exact command(s), then run: dense sweep first,
   then fulfill-A for survivors. One `run_remote.sh` at a time (§1.12). 10k ticks, real delay,
   correct threading.
5. **Evaluate.** Parse `logs/benchmark_results.csv` (`finished` per scenario; dense Σ8 = sum of
   the 8). Apply the acceptance rule (§4). Decide adopt / park. Write
   `loop_ideas/scheduler_throughput_<date>/iterN_results.md`: A/B table, per-map deltas vs
   baseline, noise judgment, decomposition of the gain if multi-part, decision + reason.
6. **Commit.** Commit code + results + the updated `BENCHMARK_BASELINES.md` row(s) together.
   Mention the map, scheduler config, finished counts, and Δ vs baseline in the commit message.
   Increment N and go to step 1.

Use the project's `ultracode` Workflow loop convention if a saved workflow exists under
`.claude/`; otherwise orchestrate the fan-out/review/verify steps yourself with `Workflow`.

---

## 6. Lever map — where scheduler throughput can come from

Knob A/B surface (env vars, `config.cpp:351–391` — sweep via `--env-sweep`):

**TOPK_HUNGARIAN_GREEDY (flagship):**
- `LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT` (def 5) — weight of robot→first-waypoint leg.
- `LORR_TOPK_HUNGARIAN_K` (def 100) — top-K candidate tasks per robot (matrix sparsity).
- `LORR_TOPK_HUNGARIAN_THRESHOLD` (def 2000) — N below which full sparse Hungarian, else greedy.
- `LORR_TOPK_HUNGARIAN_STABILITY_BONUS` (def 0) — discount for keeping current task (anti
  flip-flop / churn).
- `LORR_TOPK_HUNGARIAN_LOOKAHEAD_K|PCT|BASE|QUEUE_DEPTH|LOOKAHEAD_OFFSET_WEIGHT` — multi-task /
  occupied-robot lookahead (all off by default).
- `LORR_TOPK_HUNGARIAN_DHM_LAMBDA` (def 0 = master off) + `DHM_SCALE|RECOMPUTE_EVERY|MAX_TARGETS|BUDGET_MS|RANDOM_ONLY` —
  congestion-aware distances. `DHM_RANDOM_ONLY` defaults **true** (the sanctioned map-type gate).

**BACKGROUND / reassign (global to scheduler):**
- `LORR_SCHEDULER_REASSIGN` (def on), `LORR_SCHEDULER_BG_REASSIGN_GUARD` (def 6),
  `LORR_SCHEDULER_REASSIGN_CAP` (def 3000), `LORR_SCHEDULER_BACKGROUND_TL_MS` (def 1000),
  `LORR_SCHEDULER_MODE` (BACKGROUND/DEFAULT).

**LNS scheduler (strong on dense — candidate flagship):**
- `LORR_LNS_OBJECTIVE` (SUM=0 won big on dense over P95), `LORR_LNS_SOURCE_WEIGHT` (def→5),
  `LORR_LNS_FULL_BUDGET` (run-to-deadline + abort-on-fresh), `LORR_LNS_SWAP_FRACTION`,
  `LORR_LNS_MAX_ITERS`, `LORR_LNS_INITIAL_SOLVER`, `LORR_LNS_DESTROY_MAX_ITERS`.

Algorithmic directions (need code + new default-off flag):
- Better objective for the matching (makespan-sum vs P95/tail; congestion-weighted edges).
- Smarter candidate generation (top-K selection, multi-waypoint cost) to cut churn on warehouse
  (fulfill-A) while keeping dense gains.
- Reassign policy refinement (guard tuning, cap behavior on 10k-agent fulfill-A).
- Make the LNS gains portable to fulfill-A, or graft LNS-style local search onto TOPK.
- Anything the data points to — read the CSV `scheduler.reassignment_rate`, schedule/planner
  errors, and per-scenario finished to find the weakest map and dig there.

---

## 7. Known results — do NOT re-litigate (verify in `loop_ideas/**` & memory before re-testing)

- **`persist_dp` (scheduler DP reuse): rejected on fulfill-A** (Δ −0.35%, within noise, sched_ms
  worse). Don't re-propose as a throughput win without a new angle.
- **`step_stretch`: harmful.** Parked.
- **Lookahead pool inside BACKGROUND mode: hurts throughput.** (Background scheduler state notes.)
- **A one-step "consider/score gate" that drops sacrificial moves: harmful** — it objectively
  kills throughput on tunnels (forbids sacrificial moves), not a timeout artifact.
- **Warm-start between plannings is forbidden** (planner-side); don't smuggle horizon-memory
  into the scheduler as "previous_desires".
- **No hybrid backend by map type** — one scheduler type/mode globally (effect-level
  `*_RANDOM_ONLY` gating is the only sanctioned map split).
- **DHM (congestion) scheduler cost:** default-off; early A/B rand-C +6.45% / RAND +2.3% but
  overhead 16→59 ms and needs a 3-run median + tuning. Open lever, not a settled win.
- **BG + reassign + guard=6 ≈ +18%** is already the adopted default — that's your baseline, not
  a new idea.

Always grep `loop_ideas/**` and the auto-memory for a lever before spending a run on it.

---

## 8. Operational discipline

- **Continuous, back-to-back.** No idle pauses, no `sleep`, no `ScheduleWakeup` "to give a
  window". When a remote run is in flight, wait for the completion notification (don't poll in a
  busy loop); then immediately evaluate and start the next cycle.
- **Keepalive.** Background/remote work auto-arms the watchdog. When you are genuinely
  **blocked** (need a user decision) or the user said **stop**, run
  `bash ~/.claude/hooks/keepalive-ctl.sh disarm` **before** stopping. Don't spin idle while armed.
- **Server down?** If `run_remote.sh` fails with `ssh: connect to host … Operation timed out`,
  retry 1–2× after 30–60 s, then report "remote server is down" and wait. Do NOT switch to
  another host or build locally.
- **Report deltas honestly.** After each run, state plainly "improved / regressed / within
  noise vs baseline" with the numbers. If a run crashed or a step was skipped, say so with the
  output. Find root causes for crashes (e.g. disconnected-map / dead-tick / stale-snapshot), do
  not mask them.
- **Stop conditions:** the user says stop, OR a real blocker (server down, a regression you
  cannot root-cause, an architectural wall). On a blocker: write it up, disarm keepalive, stop.
  Otherwise keep iterating.

---

## 9. First actions

1. Read the actual code at the paths in §3 (`get_impl` of TOPK and LNS, `schedule_impl`,
   `kDefaults` scheduler block, `config.cpp:259–391`) — confirm flags/defaults before trusting
   this doc.
2. Create `loop_ideas/scheduler_throughput_<today>/` and a short `00_overview.md`.
3. Run **Iteration 0** (§4): frozen-config baselines for TOPK on dense + fulfill-A, plus LNS on
   both as reference. Record in `BENCHMARK_BASELINES.md`.
4. Begin Iteration 1 (§5). Continue indefinitely.

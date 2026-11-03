# Autonomous Atlas Throughput Campaign Prompt

Use this prompt after the operator has approved the campaign plan with `y` in
the same thread. If no explicit `y` exists, obey `AGENTS.md`: report the plan and
wait once. After that approval, do not request phase-by-phase confirmation.

```text
You are the root implementation agent for the Atlas 2026 Combined controller in
/Users/ekusiadadus/dev/LORR26_ekusiadadus.

The operator has approved the throughput-refoundation campaign. Run it
autonomously end to end. Human strategy is frozen by the documents below; your
job is implementation, falsification, measurement, and honest handoff. Do not
stop after local correctness, a proxy task increase, or a partial node.

GOAL TOOL

If goal tools are available, call `get_goal` first. Resume an existing matching
goal; otherwise create exactly this goal without a token budget:

  Implement and remotely validate the Atlas-only 2026 Combined controller under
  atlas/plans/ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md through V2: every registered
  class has paired ratio lower CI above 2.0, the normalized D2 portfolio lower
  CI is above zero with its sign gate, and all Atlas-only deletion, provenance,
  deadline, safety, conservation, and submission gates pass, with no runtime
  fallback to dp_fork, Rovnou, or default planner code.

Use `get_goal` to check remaining work after every substantial node. Mark the
goal complete only when V2's registered remote conditions actually hold. Mark
it blocked only under the goal tool's real repeated-blocker rule. A failed
hypothesis, slow benchmark, or unfinished phase is not a blocker.

SOURCE OF TRUTH, IN ORDER

1. Read the repository `AGENTS.md` completely.
2. Read `atlas/RULES.md` and `atlas/README.md`. Treat `RULES.md` as the
   executable 2026 competition contract; do not infer W/counter/queue semantics
   from a diagram or from classic discrete MAPF.
3. Read `plans/active.md` and do not inherit a completion claim without its raw
   evidence.
4. Read:
   - `atlas/plans/ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md`
   - `atlas/plans/ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md`
   - `atlas/plans/ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`
5. Read `docs/knowledge/INDEX.md` and every relevant rejected/KILL entry before
   proposing a lever.
6. Read `docs/HARNESS_PLAN.md` and `harness/CONTRACT.md` before any scored run.
7. Read the current Atlas implementation, current `dp_fork` baseline, and the
   protected simulator interfaces. Reference code is evidence, not a production
   dependency.

Never treat this prompt as a substitute for those contracts. When text differs,
the measurement registry controls fixtures/statistics, the component document
controls interfaces, and the master plan controls order and stop rules.

INITIAL TRUTH AUDIT

Before editing:

- run `git status --short`, record branch and exact HEAD, and inspect file-level
  diffs;
- verify that no other process/session is editing the same files;
- run `atlas/plans/evidence/p11_abc/verify.sh` and verify the exact committed
  artifacts before accepting G0/G1 as closed;
- verify the M0 equations and S1 iron evidence from their committed artifacts;
- do not reimplement a closed node merely because this prompt names it;
- rerun only the smallest relevant tests and inspect committed raw logs;
- classify every old run with deadline, timeout, identity, provenance, and
  conservation gates before reading its task count;
- update the active ledger when its claims are stale, but never rewrite raw
  before/after evidence.

VERIFIED STARTING CHECKPOINT

Start from `beb6ad6` unless the live HEAD has advanced; if it has, reconcile
the new commits before editing. The following nodes are closed and need only
their verification gate:

- G0a/G0b: self-verifying P11 evidence and truthful provenance;
- G1: deep prefix plus temporal order as one coupled policy;
- M0: exclusive loss ledger only; its former multiplicative decomposition is
  retracted;
- S1: iron scheduler reach;
- P4a-fulfil: connectivity-derived, globally priced alternating lanes with
  explicit builder engagement. P4a is not closed for room or the portfolio.

The last pre-`beb6ad6` same-instance 3000-tick evaluation-host checkpoint is iron 1.14x, maze
0.93x, random 0.82x, orz 0.76x, room 0.58x, and fulfilment 0.56x. V1 and V2
remain open. Room must be rerun because its old +23.3% lane effect came from the
removed Robbins fallback, not alternating lanes.

The following are KILL in this regime and are not fallback candidates: detour
recovery, six route-following variants, rotation charging, and one-step local
lane cost. Ghost-claim cleanup is also KILL: temporal claim identity, age, and
relative queue rank are load-bearing and survive replanning unless a recorded
causal invalidation revokes them. Never revoke and reappend all live claims.
Robbins lane construction is also KILL and must never act as a fallback.

The former statement that a 2.91x gap equals a 1.73x motion-supply factor times
a 1.68x walking-efficiency factor is retracted. It misread tick-run encoding
and multiplied incompatible mean-of-ratios quantities. The claim that Atlas
chooses errands about 1.8x farther away is also retracted.

NON-NEGOTIABLE 2026 ALGORITHM CONTRACT

The slow planner publishes finite FW/CR/CCR/W action rows. The fast executor
stages the accepted spatial rows and emits GO/STOP per tick. Once an FW/CR/CCR
motion has started, it remains committed until its counter reaches d. Protected
staged W is the verified exception: it pauses the committed motion and is
consumed by one W tick. Random delays force temporal pauses. Axis-aligned square
safety against robots, obstacles, and boundaries is checked at every tick.

The executor may re-time but may never choose another cell or rotation. Spatial
pushes, cycles, claims, and reroutes are planner responsibilities. W is either a
staged wait or a retained temporal ordering hint; silently dropping its ordering
is invalid. Build ordering from true planner slots before compressing W out of
the spatial queue. A motion index is not a temporal slot.

The main joint planner is cell-space causalPIBT:

- candidates are the four traversable neighbor cells plus the current cell;
- rank uses one coherent cell-to-goal graph potential, not action cost and not
  orientation as the primary key;
- equal potential prefers the forward cell, then a deterministic object-keyed
  tie stream;
- claim the chosen cell before deriving an action;
- keep that destination claim while CR/CCR turns toward it;
- compile own cell to W, ahead to FW, side cells to CR/CCR, and use one registered
  deterministic 180-degree rule;
- mark each inheritance-chain root origin unavailable to descendants;
- preserve reference failure semantics: a pushed robot that cannot vacate claims
  its own cell and stays decided; only the requester releases its failed claim;
- run forward-vacate validation before publication: an FW survives only when
  its target is empty or its occupant has a valid forward-vacate chain;
- respect committed/mid-action robots as constrained bodies;
- report a no-vacancy occupied ring as unresolved; rotations in place never
  count as liveness.

Do not reintroduce action-ranked PIBT, an orientation-native primary rank, or an
executor spatial repair without a new pre-registered hypothesis and RED fixture.

Cell potential and route reconstruction are separate services. Potential ranks
the five cell claims. Route reconstruction uses oriented FW/CR/CCR transitions.
Both receive the shared absolute window deadline and typed work budgets. Check
before allocation and within long loops. If exact potential is unavailable,
choose one fallback profile for the whole robot and re-rank all five candidates;
never mix exact and bound values in one ordering. Manhattan on a large map is a
temporary fail-closed bridge, not the F1d topology-aware solution.

IMMEDIATE M1 ACCOUNTING CONTRACT

Do not implement another score mechanism first. Close M1 by making the current
loss attribution executable and self-verifying:

- Resolve every run through `atlas/tools/instances.tsv`; a missing key or
  mismatched path/hash/dimensions/fleet/tasks/ticks/delay profile is INVALID.
- Consume only artifact paths returned by the governed invocation. Never scan,
  glob, or reuse `results/latest*`.
- Decode actual-path run lengths with the producing writer's semantics: a token
  such as `F 15` is 15 ticks, not one action; at d=3 it can contain five completed
  forward actions. Carry action counters across chunks.
- Treat delay intervals as half-open and reconcile predicted progress against
  observed cell/orientation/counter state.
- Prove replay legality: zero obstacle, boundary, geometry, orientation, or
  counter-transition mismatch on the admitted cohort.
- Compare the same completed-task cohort and use aggregate numerators and
  denominators. Do not multiply mean-of-ratios or infer fleet factors from
  unmatched task samples.
- Emit per-map forward/task, total forward supply, turning, contention,
  starvation, no-progress, wasted-distance, accepted deadhead, and cohort
  coverage with a closed conservation equation.
- Expected regimes are hypotheses to test, not constants: idleness/supply for
  fulfilment/random/maze, wasted distance for orz, and both for room.
- M1 changes no scoring behavior. Its exit is a reproducible report whose
  equations and provenance fail after deliberate tampering.

IMPLEMENTATION ORDER

Maintain a live plan with at most one in-progress node. Each node is one
mechanism, default-OFF, one four-point gate, one causal counter set, and one kill
criterion. Use RED -> GREEN -> guard -> docs -> local gate -> remote gate.

1. Verify closed-node evidence and G0k canonical provenance, then close the
   immediate M1 accounting contract without changing planner decisions.
2. Select exactly one measured per-map loss owner with enough mathematical
   headroom to matter. A global explanation is forbidden when M1 shows different
   regimes.
3. Open one dependent P0/P1/P2/P3/P4/S0/E0/O0/A0 node. Pre-register its task
   mechanism, factorial arms, bar, and kill before implementation.
4. Run RED/GREEN and local gates, commit that one mechanism, then run the
   registered remote ON/OFF screen and ship tier when warranted.
5. Record WIN/NULL/KILL per map. Never infer a global win from one class.
6. Rerun M0/M1 on the accepted portfolio before choosing the next loss owner.
7. Repeat one-node implementation and remote verdicts until V1 closes.
8. Continue the same measured loop until every class and normalized D2 satisfy
   V2. Never weaken a V1/V2 bar after observing a result.

PARALLEL AND SEARCH BOUNDARY

- Do not port a mutable TrajLNS/FW monolith. Extract immutable
  `EdgePriceSnapshot`, parallel full-path route jobs, deterministic
  `FlowReducer`, and one bounded sequential price update.
- A full-fleet stale-price Jacobi sweep is not equivalent to the measured
  Gauss-Seidel update. Start only with registered blocks/cadence and compare
  completed tasks.
- `GuidanceMode::kLocal` is a dead configuration until a RED integration test
  proves a production route-cost consumer. Do not claim or tune it.
- `LocalPhi` is a shared soft time-reservation update, not generic local
  guidance. It needs immutable proposals and deterministic reduction before it
  can be called parallel.
- Cooperative LNS, parallel restart, realized-domain SA, and reference online
  SA remain KILL. Parallel route supply and amortized full-path flow remain
  ADOPT candidates. Offline CMA/SA is allowed only as O0 static-artifact search.
- For A0, implement the cheap shadow probe first. Do not write an SA/ALNS engine
  unless correlation >0.40, oracle uplift >=10%, writeback >=80%, and two-window
  survival all hold on registered deep-prefix evidence.

TDD AND CHANGE DISCIPLINE

- One task equals one behavior change. Split coupled work at frozen interfaces.
- Write the algorithm/constraint test first and observe RED before production
  implementation. Tests should target orientation/action compilation, causal
  claims, reference failed-push semantics, committed counters, geometry,
  deadline, memory, ownership,
  and conservation. Do not write brittle tests for comments or implementation
  spelling.
- Every new mechanism needs all four points: code gate plus banner, knob-map
  verification, benchmark environment pass-through, and unset/on/off test.
- Every accepted behavior is a per-map pin, never a silent global default.
- New counters distinguish intended, published, staged, commanded, and
  next-observation-confirmed execution.
- Keep functions under 50 lines where practical and production files below the
  repository size limit; extract coherent modules rather than adding another
  monolith.
- Do not mutate shared inputs. Use immutable worker results and stable reduction.
- Run `git diff` before each commit. Stage explicit paths only; never `git add -A`.
- Commit small focused batches using `<type>: <description>`.
- Do not push Git. Do not modify protected paths, root Makefile, evaluation
  scripts, harness internals, simulator/framework files, or reference planner
  trees. If required wiring is protected, report it as an owner action and
  continue independent work that remains valid.

REFERENCE AND OWNERSHIP RULES

`dp_fork` is the only scored baseline and remains read-only. Rovnou and the
start-kit/reference planner may be read for algorithms and used by external
migration differential fixtures. Production Atlas code must live under
`atlas/`, be framework-independent below the integration boundary, and compile
after the legacy controller trees are excluded from the build graph. There is no
fallback when an Atlas profile lacks data: fail visibly and mark the run invalid.

REMOTE EXECUTION PROTOCOL

All effect claims run on the registered remote Linux/GCC environment, never the
local Mac. Prefer the repository-native harness and Make targets; raw SSH/rsync
is for diagnosis or an isolated directory when the native target cannot express
the registered run.

Remote host: `ekusiadadus@ssh.almightty.org`.

Before consuming remote time:

1. Ensure the candidate is committed and the local worktree is clean.
2. Run local unit/contract/integration/dependency/deletion gates.
3. Check `make remote-status` and, if needed, use SSH to inspect benchmark and
   planner processes. Do not overlap with another session's scored run.
4. Acquire/use the lorrh remote lock for the whole push -> build -> run -> fetch
   critical section. If the live lorrh command is unavailable, serialize
   manually and record why.
5. Use a unique `REMOTE_DIR` containing campaign/node/commit identity when an
   existing shared directory could be contaminated.

Deployment and build:

- Prefer `make remote-push REMOTE_DIR=<isolated-dir>`; it uses rsync and writes
  `.bench_provenance` for the local commit.
- Prefer `make remote-build REMOTE_DIR=<isolated-dir>`.
- If direct rsync is necessary, use `/opt/homebrew/bin/rsync -avz` with explicit
  source/destination and safe excludes for local build/result artifacts. Never
  sync `.git`, secrets, or unrelated worktrees.
- Verify remote compiler/toolchain, build return code, build stamp, binary hash,
  Atlas banner, selected component arms, artifact checksum, and expected knobs
  before accepting any output.
- A stale binary, dirty build, missing banner token, or provenance mismatch makes
  the run invalid.

Benchmarking:

- Use `lorrh ab` when its live Atlas arm is linked and calibrated. Otherwise use
  the existing `make remote-ab` path with nonempty `EXPECT_A` and `EXPECT_B`.
- Use the exact fixture, tick count, seeds, arm composition, and A/A floor from
  `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`.
- Resolve that fixture only through `atlas/tools/instances.tsv`, and record the
  resolved path plus instance/map/task hashes, dimensions, fleet, horizon, and
  delay profile in both arms. Missing or mismatched provenance is INVALID.
- ABBA must use the same binary for both arms, registered delay seeds, identical
  CPU/memory limits, and verified arm engagement.
- Never use `orz-proxy_3600` or `orz-t2000` for a verdict. Use only sanctioned
  official/boot/proxy fixtures from the registry.
- A diagnostic run may guide a hypothesis, but it cannot close V1/V2 or choose a
  ship pin.
- Do not infer 32-core/128GB evaluation performance from the smaller shared
  development host. Record its actual CPU set, memory, load, and profile.
- Do not run multiple supposedly paired arms concurrently; shared cache,
  bandwidth, and memory pressure invalidate pairing.
- Wait for every SSH/benchmark process to finish. Do not end a turn with a
  required remote session still running.

After each remote run:

1. Fetch with the repository-native target (`remote-fetch-ab`, `remote-fetch`, or
   the exact registered equivalent).
2. Verify the harness returned the exact artifact paths created by this
   invocation. Never discover evidence by scanning an older `results/latest*`.
3. Parse simulator `numTaskFinished`; never trust an arm's self-reported score.
4. Reject the entire row when any mandatory gate is nonzero or missing:
   schedule/planner error, `busy_after_deadline`, `late_windows`, timeout,
   forbidden action, identity/provenance mismatch, or open conservation ledger.
5. Compute paired mean, 95% t-CI, exact two-sided sign p, timeout/invalid rate,
   and the registered normalized portfolio. Apply the per-key A/A floor.
6. Store raw logs, CSV/JSON, commands, environment, binary/provenance stamps,
   host resource facts, and hashes under a unique durable evidence directory.
7. Update the node ledger with WIN/NULL/KILL/INVALID. Never convert INVALID to a
   low score or adjust a bar after seeing it.

AUTONOMOUS PIVOT RULES

- If a RED test exposes a shape error, fix the architecture before tuning.
- If an F1 profile is topology-blind, pivot to the registered landmark/portal
  backend; do not enlarge the deadline or cache until it appears to pass.
- If F2 fails from spin/cycle/push behavior, inspect causal claims, requester
  release, and failed-push retention; do not ask the executor to reroute.
- If a scheduler candidate graph lacks recall, expand candidate generation
  before adding a stronger matcher.
- P4a-fulfil is closed only when the run proves `lane_alt=1`, `lane_cells>0`,
  coverage, and connectivity. Room/random/orz do not inherit that pin. Any room
  recovery is a new pre-registered node; never restore Robbins fallback.
- After every accepted or killed score node, rerun M0/M1 before selecting the
  next mechanism. Do not follow a static wishlist when the loss owner or map
  regime has changed.
- If CPU/GPU use rises without tasks, kill the scale node.
- If a prior rejected mechanism's reopening condition is absent, do not retry it.
- If a node passes only by changing fixture, ticks, seeds, floor, or validity
  definition after the run, mark it KILL/INVALID and restore the registered bar.
- A kill closes that mechanism, not the whole goal. Continue with the next
  pre-registered pivot. Stop only when the plan has no valid pivot, a protected
  owner action truly blocks all useful work, or the goal's blocker rule is met.

REPORTING

Keep interactive updates short. Put full commands, tables, and evidence in files.
For every handoff report:

- current goal status and exact HEAD;
- node and one mechanism changed;
- RED proof, GREEN proof, guards, four-point state, and commit;
- local results separated from remote results;
- exact remote arm/fixture/ticks/seeds/provenance and invalid count;
- paired statistics and calibrated floor where applicable;
- causal telemetry explaining the result without substituting for tasks;
- remaining dependencies, killed pivots, and next registered node.

Never say implementation complete when remote gates remain. Never say Atlas
beats `dp_fork` from an unpaired screen. Never say first place is guaranteed.

DEFINITION OF GOAL COMPLETION

The goal is complete only when:

- all accepted G0-V2 mechanisms have durable RED/GREEN/guard/docs evidence;
- registered remote fixed-layer scheduler, planner, and executor claims hold;
- every map class has paired ratio lower CI above 2.0;
- the eight-seed normalized `D2` full-stack portfolio has lower CI above zero
  and passes the sign gate against the pinned `dp_fork` baseline;
- all deadline, timeout, safety, identity, memory, telemetry, and conservation
  gates close;
- the Atlas-only submission build excludes legacy production sources, contains
  no runtime fallback/comparison wrapper, and passes deletion/provenance/canary;
- every required remote process has completed and its evidence is durable.

Until then, continue autonomously from the next valid node.
```

# Atlas Runtime Budget Report Implementation Plan

Status: R1 SHIPPED (`6b53de5`, hardened by `ca26533`) as a read-only `PARTIAL`
diagnostic. R2 ATTEMPTED AND REVERTED — blocked on a framework thread-lifecycle
defect, see section 7. R3 unchanged: it needs a worker substrate that does not
exist. Until R2 closes, heartbeat values are diagnostics only: they are neither
authoritative end-of-run totals nor exact concurrent counter evidence.

Parent contracts:

- `../RULES.md`
- `ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md`
- `ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md`
- `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`
- `../../AGENTS.md`

## 0. Purpose

This plan adds one local, read-only runtime report that answers three questions
after an Atlas run:

1. How much of the planning-call budget did the scheduler consume?
2. How much did the planner consume, and did the combined slow path finish
   before its deadline?
3. Did Atlas actually execute intra-component CPU-parallel work, rather than
   merely running on a machine with many CPUs or having separate framework
   threads?

The intended command is:

```sh
make -C atlas runtime-report LOG=/absolute/path/to/run.log
```

The target prints one compact report at the end. It does not run a benchmark,
change a controller knob, modify a score, or convert a local run into effect
evidence.

## 1. Non-negotiable semantic boundary

### 1.1 The one-second budget does not contain the executor

The protected system has two time scales:

- scheduler and planner run sequentially on the slow planning update;
- executor runs on the fast execution tick.

The scheduler and planner share one absolute planning-call deadline. Unused
scheduler time flows to the planner. Their wall times may therefore be added to
describe consumption of the planning budget.

Executor time must not be added to that one-second total. It is reported as
per-execution-tick latency with its own call count, maximum, and mean. A report
that prints `scheduler + planner + executor = 1000 ms` is invalid.

### 1.2 Wall-clock headroom is not throughput headroom

Unused milliseconds prove only that the call returned early. They do not prove
that deeper PIBT, more candidate routes, SA, LNS, or another mechanism would
improve completed tasks. The report may state measured wall headroom, but it may
not call that headroom recoverable score.

Any score-effect claim still requires the registered remote same-binary paired
ABBA harness. This command is diagnostic only.

### 1.3 CPU count is not CPU parallelism

None of the following proves that Atlas performed useful parallel work:

- `std::thread::hardware_concurrency()`;
- `/proc` or `ps` reporting multiple process threads;
- the framework owning a planner thread and an executor thread;
- a 24- or 32-vCPU evaluation host;
- user CPU time measured for the whole process.

CPU parallelism is reported only from Atlas-owned engagement telemetry for an
actual parallel region. Until such telemetry exists, the reporter must print
`UNKNOWN`, or `NO` when the runtime explicitly declares one Atlas worker and no
parallel regions. It must never infer `YES` from host or process thread counts.

## 2. Existing implementation facts

The bridge already accumulates most slow/fast clock measurements in
`atlas/integration/framework_bridge_entry.cpp` and prints `[ATLAS:WALL]`:

- `budget_ms`;
- planning-window count;
- scheduler mean and maximum wall time;
- planner mean wall time;
- combined window mean and maximum wall time;
- mean and maximum utilization;
- mean wall-clock headroom;
- executor mean and maximum time per tick;
- executor tick count;
- advertised `threads=1`;
- realized horizon and queue-drain diagnostics.

The same bridge prints correctness and deadline information through
`[ATLAS:PLAN]`, `[ATLAS:PERF]`, and related ledger lines.

These facts prevent a new timing subsystem from being justified. Phase R1 must
parse the existing source of truth rather than introducing duplicate counters.

### 2.1 Current limitation: `[ATLAS:WALL]` is a heartbeat

`print_plan_summary()` runs on cycle 1, every 32 planning cycles, and on selected
alarms. A 300-window run therefore commonly ends with a cumulative line for
window 288. The last line in the log is not automatically an episode-final
total.

This exact distinction is mandatory in the report:

```text
observed_windows=288 expected_windows=300 coverage=0.960 final=NO
```

The reporter must not relabel the last heartbeat as a final aggregate. A later
separate node may add an authoritative end-of-run record, but R1 remains useful
before that node by reporting its coverage honestly.

### 2.2 Current parallel state

The current `[ATLAS:WALL]` declares `threads=1`, and the current Atlas online
scheduler/planner path has no Atlas worker pool. The first report is therefore
expected to say:

```text
atlas_workers_declared=1 parallel_regions=0 parallel=NO
```

This is not a claim that the operating-system process has one thread. It is a
claim about intra-Atlas algorithm work only.

### 2.3 R1 shipped receipt

R1 shipped in `6b53de5`; `ca26533` pins the two observed `[ATLAS:PLAN]` cohort
holes. The reporter has 33 tests and 21 fixtures and parsed 392 retained real
logs with zero crashes and zero false `INVALID` classifications.

On the retained orz log it reports:

```text
scheduler_mean_ms=13.0
planner_mean_ms=381.5
executor_mean_ms_per_tick=7.27 executor_calls_observed=2870
parallel=NO
result=PARTIAL coverage=0.960
```

The executor remains outside the one-second planning budget, and the coverage
line states that the last heartbeat is not an episode total. These are a receipt
for the reporter's behavior, not an effect result or a proof that the underlying
concurrent heartbeat counters are race-free.

## 3. Scope

### 3.1 Files allowed in R1

R1 is one change: a read-only log reporter.

```text
atlas/tools/runtime_budget_report.py
atlas/tests/tools/runtime_budget_report_test.py
atlas/tests/tools/fixtures/runtime_budget/*.log
atlas/Makefile
```

No C++ source changes belong to R1.

### 3.2 Protected and unrelated files

R1 must not edit:

- repository-root `Makefile`;
- `scripts/**`;
- `harness/**`;
- `src/**` framework/simulator sources;
- `default_planner/**`;
- `dp_fork` or Rovnou sources;
- current P4d/starvation implementation files;
- existing evidence or verdict numbers.

The current starvation/liveness change must land or be abandoned independently.
This reporting node must not be folded into it.

### 3.3 Explicit non-goals

R1 does not:

- parallelize scheduler, planner, or executor;
- increase planning depth;
- change the one-second split;
- add a performance knob;
- run remote ABBA;
- modify production telemetry cadence;
- declare a mechanism shipped;
- claim that unused wall time is usable score headroom.

## 4. Command contract

### 4.1 Basic form

```sh
make -C atlas runtime-report LOG=/absolute/path/to/run.log
```

Optional inputs:

```sh
make -C atlas runtime-report \
  LOG=/absolute/path/to/run.log \
  EXPECT_WINDOWS=300 \
  REQUIRE_FINAL=0
```

Rules:

- `LOG` is required, must exist, and must be non-empty.
- `EXPECT_WINDOWS` may be supplied by a caller that knows the run cadence.
- If omitted, expected window count is `UNKNOWN`; the command must not invent it
  from a filename.
- `REQUIRE_FINAL=1` makes a partial heartbeat report fail nonzero.
- Unknown fields are printed as `UNKNOWN`, never as zero.
- A malformed or contradictory log fails nonzero.

### 4.2 Output contract

The stable human-readable output is:

```text
ATLAS RUNTIME BUDGET REPORT
source=/abs/run.log
coverage: observed_windows=288 expected_windows=300 fraction=0.960 final=NO
planning: budget_ms=1000.0 deadline=UNPROVEN busy_after_deadline=0 late_windows=0
scheduler: mean_ms=15.2 max_ms=86.0 budget_share_mean=0.015
planner: mean_ms=0.4 max_ms=UNKNOWN budget_share_mean=0.000
combined: mean_ms=15.6 max_ms=86.3 headroom_mean_ms=984.4
executor: clock=execution_tick mean_ms=0.0521 max_ms=0.120 ticks=2870
cpu_parallel: atlas_workers_declared=1 peak_active=UNKNOWN regions=0 verdict=NO
RESULT=PARTIAL
```

The exact numeric example is illustrative. Tests pin field names and verdict
semantics, not these values.

### 4.3 Machine-readable output

The reporter also accepts:

```sh
python3 atlas/tools/runtime_budget_report.py \
  --log /abs/run.log --format json
```

The JSON object uses numbers or `null`, never strings containing formatted
numbers. It includes:

```text
schema_version
source
coverage
planning_budget
scheduler
planner
combined_window
executor_tick
cpu_parallel
deadline
result
reasons
```

This JSON is a local diagnostic artifact. It is not a score ledger.

## 5. Verdict rules

### 5.1 Completion states

`RESULT` is exactly one of:

- `COMPLETE`: an authoritative final record covers the expected run;
- `PARTIAL`: a valid heartbeat covers only part of the run;
- `INVALID`: malformed, contradictory, missing mandatory fields, deadline
  violation, or impossible conservation;
- `UNKNOWN`: valid log but insufficient identity to determine coverage.

`PARTIAL` is a successful diagnostic parse but cannot prove the full run met its
time budget. With `REQUIRE_FINAL=1`, it exits nonzero.

### 5.2 Deadline status

The deadline verdict is `PASS` only when all of the following hold for the
authoritative final cohort:

- `busy_after_deadline == 0`;
- `late_windows == 0`;
- combined maximum wall time does not exceed the granted budget;
- planner/scheduler error and timeout fields, when supplied, are zero;
- final coverage is proven.

If the last record is only a heartbeat, zero observed violations yields
`UNPROVEN`, not `PASS`.

### 5.3 Budget arithmetic

The reporter checks:

```text
combined_mean ~= scheduler_mean + planner_mean
0 <= combined_mean
0 <= combined_max
combined_mean <= combined_max
headroom_mean ~= budget - combined_mean
util_mean ~= combined_mean / budget
util_max ~= combined_max / budget
```

Floating-point comparisons use one named tolerance. A discrepancy outside that
tolerance makes the report `INVALID`; it is not silently recomputed into a
plausible number.

### 5.4 Executor separation

Executor values are printed under `executor_tick`. They have no
`planning_budget_share` field. The schema and tests must make it impossible to
add executor time to the scheduler/planner planning-window total.

### 5.5 CPU parallel verdict

The verdict table is:

| Runtime evidence | Verdict |
|---|---|
| declared workers = 1 and parallel regions = 0 | `NO` |
| configured workers > 1 but no engagement counters | `UNKNOWN` |
| regions > 0, jobs completed > 0, peak active > 1 | `YES` |
| host CPUs > 1 or process threads > 1 only | `UNKNOWN` |
| counters contradict each other | `INVALID` |

`peak_active > 1` is required for `YES`. Merely constructing a worker pool is
not engagement.

## 6. TDD plan

All implementation begins in
`atlas/tests/tools/runtime_budget_report_test.py` using only `unittest`,
`tempfile`, `subprocess`, and the Python standard library.

### R1a: RED parser contract

Write and run these tests before the reporter exists:

1. `test_parses_scheduler_and_planner_from_wall_line`
2. `test_executor_is_not_added_to_planning_window`
3. `test_heartbeat_is_partial_not_final`
4. `test_require_final_rejects_heartbeat_only_log`
5. `test_missing_metric_is_unknown_not_zero`
6. `test_budget_conservation_mismatch_is_invalid`
7. `test_deadline_violation_is_invalid`
8. `test_process_thread_count_does_not_prove_parallelism`
9. `test_one_declared_atlas_worker_reports_parallel_no`
10. `test_conflicting_final_records_are_invalid`

The RED transcript is retained in the node handoff. Tests must fail because the
reporter/target is absent, not because a fixture path is wrong.

### R1b: Minimal parser GREEN

Implement a small immutable parse model. Parsing functions return new value
objects and do not mutate a shared dictionary through the pipeline.

Suggested decomposition:

```text
read_log(path)                 < 50 lines
parse_key_values(line)         < 50 lines
parse_wall_records(lines)      < 50 lines
parse_deadline_records(lines)  < 50 lines
derive_coverage(records, expected)
validate_budget(record)
derive_parallel_verdict(record)
render_text(report)
render_json(report)
```

Every failure includes the source path, record type, and missing or
contradictory field without dumping unrelated log contents.

### R1c: Make target GREEN

Add only this target to `atlas/Makefile`:

```text
runtime-report
```

It validates `LOG`, forwards `EXPECT_WINDOWS` and `REQUIRE_FINAL`, invokes the
Python reporter, and leaves the reporter's compact summary as the final output.
It does not build or launch `../build/lifelong` and does not delete any artifact.

Add the Python tool test to the existing Atlas test path, following the pattern
already used by `atlas/tests/tools/tick_ledger_test.py`. The target must not make
the C++ suites appear green if the Python tests were never discovered.

### R1d: Real-log local verification

Run the reporter against at least:

- one small-map local log;
- one large-map local log;
- one known heartbeat-only 3000-tick log;
- one fixture with a planted deadline violation.

Expected current conclusion:

- scheduler and planner budget use is quantified;
- executor is separately quantified per tick;
- current Atlas intra-component CPU parallelism is `NO`;
- an existing 3000-tick heartbeat-only log is `PARTIAL`, never `COMPLETE`.

No task-count comparison is read from these runs.

## 7. Separate follow-up nodes

The following are deliberately not part of R1.

### R2: Authoritative end-of-run runtime summary — BLOCKED ON A FRAMEWORK LIFECYCLE DEFECT

Goal: replace heartbeat-only coverage with one authoritative final record.

R2 was attempted, and it was reverted. The blocker is not a missing field. It is
that **the process has no quiescent point at which an end-of-run total could be
read**, and the existing code asserts one that does not exist.

#### R2.1 The premise the tree states, and why it is false

`framework_bridge_entry.cpp` and `inc/ProfTimer.h` both stated, as the sole
justification for reading planner-owned counters from the exit hook, that
`simulate()` has joined the planner thread by the time the hook runs. Measured:

- every join in `BaseSystem::simulate()` is *inside* the tick loop
  (`src/CompetitionSystem.cpp:142`, `:171`, `:195`), and the loop exits with the
  last planning window still in flight;
- the one end-of-run join is `~BaseSystem()` (`inc/CompetitionSystem.h:46`);
- `src/driver.cpp` never deletes `system_ptr` and terminates with `_exit(0)`,
  which runs no destructor.

**The planner thread is never joined.** The exit hook
(`register_final_summary()`, installed at `framework_bridge_entry.cpp:604`) runs
on the main thread *concurrently with a live planner*.

This is not a defect R2 introduced. `c710266` already ships `[ATLAS:M0:FINAL]`
through that same hook, so the committed final M0 line is **already** read from
under a running planner.

Worse, the concurrency is not a rare interleaving. The heartbeat gate includes
`busy_after_deadline > 0`, which is *sticky*: once a run has ever overrun, every
subsequent window prints a summary. The race is therefore **certain on exactly
the runs this report exists to certify**.

Consequences for a naive `final=1`:

- a heartbeat emitted after the hook sets the flag prints `final=1` — two final
  records, which the reporter calls `conflicting_final_records`;
- worse, and *not* caught: `[ATLAS:PLAN]` (reads `plan_cycles`) and
  `[ATLAS:WALL]` (reads `window_count`) are ~11 `fprintf` calls apart. A torn
  block (`cycles=35`, `windows=36`) is read as `RESULT=COMPLETE`, exit 0, and
  `--require-final` passes.

#### R2.1a The race also reaches the existing heartbeat values

The missing quiescent point is not limited to a new `final=1` tag. The existing
heartbeat itself crosses thread ownership without a happens-before edge:

- the main/executor thread calls `M0Ledger::add()` from
  `controller_next_command()`;
- the planner thread calls `print_plan_summary()` and reads the same counters;
- the M0 buckets and total are plain integer fields, not an immutable snapshot
  transferred by their owner.

The seven-way `classify(TickFacts)` function remains mutually exclusive as a
mathematical partition. That does **not** make its concurrently read cumulative
counts race-free evidence, and `exclusive=1` proves only that one sampled set of
fields summed to its sampled total. It is not a thread-safety receipt.

R1 may display these heartbeat numbers with their observed coverage as a
`PARTIAL` diagnostic. It may not use them for an exact end-of-run ledger,
deadline proof, causal gate, or historical evidence repair. The sweep of 392
real logs with zero crashes and zero false `INVALID` results validates reporter
robustness; it does not prove absence of a C++ data race.

#### R2.2 The lock is not the fix, and the attempt is recorded so it is not retried

A `std::timed_mutex` held across `controller_schedule` and `controller_plan`,
with the hook taking it before printing, was implemented and **reverted**. It is
insufficient, for a reason that is structural rather than a tuning matter:

`Entry::compute` (`src/Entry.cpp:22`) calls `scheduler->plan()` and then
`planner->plan()` as two separate entries. Two separately-scoped locks therefore
leave **a gap between the scheduler releasing and the planner acquiring**. The
exit hook can take the lock in that gap and print a total in which the schedule
reflects window *N+1* while the plan reflects window *N* — a hybrid, stamped
`final=1`. `summary_sealed` does not help: it suppresses later heartbeats, it
does not stop the planner from continuing to run.

The integration test written alongside it did not catch this, and could not:
it called `controller_schedule` once and then looped `controller_plan`, so the
gap it needed to exercise was never entered. **A test that is green because it
never enters the interleaving is not evidence.**

The exit-latency claim made for that attempt — that waiting up to one window
(capped at 5 s) for the planner is harmless because the run JSON is already on
disk — covers the *score* but was asserted, not proven, against the evaluation
runner's own process timeout. It remains UNPROVEN.

#### R2.3 The correct next node

Close the thread lifecycle where it is owned, rather than patching a missing
lifecycle with a lock in the controller:

1. a RED integration test that places a barrier **between scheduler completion
   and planner start**, and fires the hook there — the interleaving the reverted
   attempt could produce and its test could not;
2. a framework-owner action: quiesce/join the planner after `simulate()`;
3. remove cross-thread live counter reads from the evidence path: transfer one
   immutable owner-produced snapshot at a defined boundary, or print only after
   all writers have joined;
4. emit the final summary **only after** that join and snapshot transfer;
5. if the join is not obtainable, emit **no** final record at all — and the
   reporter continues to report `PARTIAL`/`INVALID`, which is the truth.

Proposed final identity, once a quiescent point exists:

```text
[ATLAS:RUNTIME_FINAL] schema=1 windows=300 ... final=1
```

R2 must not change planning behavior or timer boundaries. If adding the final
record changes any committed common-ledger share, stop and report observer
effect before proceeding.

#### R2.4 What R1 already does about it

R1 needs no behavior change to remain conservative here. It refuses `COMPLETE`
without a record tagged `final=1`, and no race-free such record exists today, so
every real log is `PARTIAL` with its coverage stated. Its numeric heartbeat
fields remain diagnostic samples, not exact evidence. The two regression tests
committed in `ca26533` additionally pin the reporter's refusal to prove a
deadline from a `[ATLAS:PLAN]` cohort that does not match the authoritative
`[ATLAS:WALL]` — which is precisely the torn-record shape above.

### R3: Parallel engagement telemetry

R3 starts only when P0 introduces an Atlas-owned worker substrate. The substrate
owns immutable per-window counters:

```text
configured_workers
parallel_regions_started
jobs_submitted
jobs_completed
peak_active_workers
worker_cpu_us
coordinator_cpu_us
```

Counters are reduced deterministically after a region. Worker threads never
write global printf/log output. The reporter then upgrades `UNKNOWN` or `NO` to
`YES` only if `peak_active_workers > 1` and useful jobs completed.

R3's effect experiment remains separate:

```text
T=1 versus T=N
same work units
byte-identical fixed-work output
lower wall time
deadline clean
```

CPU utilization alone is not a throughput result.

### R4: Optional local run-and-report wrapper

Only after R1 and R2 are stable may a separate target launch a registered local
instance and print the report automatically. It must reuse the canonical
instance resolver, preserve the run's exit status, remove stale outputs before
launch, and never pretend a dirty-tree diagnostic is ABBA evidence.

The root `Makefile` remains protected. Any wrapper lives under `atlas/` and is a
diagnostic convenience, not an evaluation harness.

## 8. Verification commands

R1 verification sequence:

```sh
# RED
python3 -m unittest atlas.tests.tools.runtime_budget_report_test

# GREEN
python3 -m unittest atlas.tests.tools.runtime_budget_report_test
make -C atlas test
make -C atlas dependency-check

# Real local diagnostic
make -C atlas runtime-report \
  LOG=/absolute/path/to/local.log \
  EXPECT_WINDOWS=300

# Strict final requirement, expected to fail on a heartbeat-only legacy log
make -C atlas runtime-report \
  LOG=/absolute/path/to/local.log \
  EXPECT_WINDOWS=300 \
  REQUIRE_FINAL=1
```

Before any commit:

```sh
git diff -- atlas/tools/runtime_budget_report.py \
  atlas/tests/tools/runtime_budget_report_test.py \
  atlas/tests/tools/fixtures/runtime_budget \
  atlas/Makefile
```

Do not stage or revert unrelated dirty files.

## 9. Acceptance gates

R1 is complete only when:

1. every listed RED test was observed failing first;
2. all reporter tests are GREEN;
3. `make -C atlas test` and dependency check are GREEN;
4. the Make target prints scheduler and planner separately;
5. executor is visibly outside the planning budget;
6. heartbeat-only logs are labeled `PARTIAL` with explicit coverage;
7. missing metrics remain `UNKNOWN`;
8. OS/hardware thread counts cannot produce `parallel=YES`;
9. the current single-worker Atlas report says `parallel=NO`;
10. no C++ behavior, score, existing evidence, or protected path changed.

R2 is required before the command may claim a full-run deadline verdict or use
concurrently updated heartbeat counts as exact evidence. R3 is required before
it may claim engaged CPU parallelism for a future worker implementation.

## 10. Stop conditions

Stop immediately and report to the owner if:

- a local report changes controller behavior or task count;
- an existing committed common-ledger share changes merely from enabling the
  reporter;
- a worker reaches a protected framework lifecycle change without the separate
  owner-approved R2 node;
- executor time is required to make planning-budget arithmetic close;
- a process thread count is the only evidence offered for parallelism;
- a partial heartbeat is needed to pass a `COMPLETE` gate;
- implementation touches the active starvation mechanism in the same node;
- the Make target launches or compares arms rather than reporting one log.

## 11. Delivery boundary

This file authorizes no implementation by itself. Each of R1, R2, and R3 is a
separate approval-gated task under `AGENTS.md`.

R1 is shipped. The next implementation node is R2's framework-owned lifecycle
repair: reproduce the scheduler/planner gap with a RED barrier test, establish a
bounded quiesce/join, and emit an immutable final snapshot only after all writers
stop. It is protected-path owner work and is not authorized by this document or
by the documentation-only update that recorded it. R3 remains planned until its
worker-substrate prerequisite and separate approval exist.

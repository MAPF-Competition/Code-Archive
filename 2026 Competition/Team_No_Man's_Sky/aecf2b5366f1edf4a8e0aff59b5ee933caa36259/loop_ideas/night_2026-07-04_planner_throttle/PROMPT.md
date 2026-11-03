# Overnight campaign: fleet throttle (disabling agents) — Combined planner-side, then S-track scheduler-side

You are running an autonomous OVERNIGHT benchmark campaign. The user is asleep and
will NOT answer questions. Work until the morning or until explicitly told "стоп".
The night has TWO parts (run Part 2 when Part 1 is fully done — do not stop early)
plus a fallback backlog so you are never idle.

## Part 1 mission — planner-side throttle on EPIBTX(3)

Evaluate the planner-side throttle ("disabling agents", mechanism 3+4 of
`solution/readme/todo/35_disabling_agents.md`) on **EPIBTX(3)** across the big maps:
**fulfill-A, fulfill-B, iron, orz, bos**. Sweep the knobs broadly, find per-map
winners, confirm them with a second run, document everything. Local validation
(mac, `loop_ideas/disabling_agents_local_validation/REPORT.md`) found
**fraction=0.9 + retreat = +13%** on both local maps — the server must confirm or
refute this on real maps.

## Mechanism under test (already merged, default-off, byte-identical when off)

The scheduler assigns tasks to everyone; the PLANNER keeps only the
`ceil(fraction·N_tasked)` agents CLOSEST to their targets active. The rest — only
those with an UNOPENED task (`!task_opened && targets.size()>=2`) — get their goal
replaced: own cell (stand) or nearest parking cell (retreat, ParkingField:
dead-ends/corners/wall-adjacent). Optional weight multiplier for parked agents.

Knobs (env):
- `LORR_EPIBTX_THROTTLE_FRACTION`   — 1.0 = off (control), <1.0 = throttle.
- `LORR_EPIBTX_THROTTLE_RETREAT`    — 0 = stand in place, 1 = go to parking.
- `LORR_EPIBTX_THROTTLE_POWER_SCALE`— objective weight of parked agents (1.0 = keep, 0 = zero).
- `LORR_THROTTLE_PARKING_MIN_SCORE` — which cells count as parking (2 default; 1 = wall-adjacent too).

## Hard rules (violating any of these ruins the night)

1. ALL builds/runs ONLY via `./scripts/run_remote.sh` (rsync→build→run→pull). Never
   build or run anything locally. One run at a time — the remote build dir is shared,
   NO parallel run_remote invocations.
2. Threading by map size: fulfill/iron/bos → `--parallel 4 --threads 16`;
   **orz → `--parallel 1 --threads 16` strictly serial** (one instance ≈78GB RAM;
   two = OOM). Never mix orz into a multi-scenario call. Always `--build-jobs 64`.
3. Always `--steps 10000`, real delay (no `--delay disable`), per-scenario
   plan-budget defaults (never pass `--plan-budget-ms`). `PULL_JSON=0` env on every run.
4. Planner frame: `--planners "EPIBTX(3)" --schedulers TOPK_HUNGARIAN_GREEDY
   --guidances ENABLE`. Note: `LORR_PRIORITY_FIELD=PROGRAM` is now the compiled
   default (intersections ×100 + decay 0.5 on warehouse; no-op on other maps) —
   that IS the submit reality, test on top of it, do not disable.
5. Every sweep batch MUST include the in-run control cell `FRACTION=1.0` — compare
   within-run, not against memory.
6. **FORBIDDEN combo:** fraction < 0.7 with retreat=0 AND power_scale=1.0 (stand
   mode) — local validation showed −49% (corridor clogging). Don't waste cells on it.
7. Noise protocol: max TWO runs per point, report mean + spread. fulfill/iron noise
   1-3% per run, orz ~7% (1-run orz deltas below ~7% are NOT conclusions — say so).
8. Git: create branch `planning-<next-free-N>/epibtx-throttle-big-maps` off current
   main (find next free N via `git branch -a | grep planning-`). Commit after every
   completed batch (results + docs). NEVER push to main; push the branch and open a
   PR at the end (`gh pr create` is broken — use
   `gh api repos/MAPF-COMPETITION-REPOS/LORR26_Straple/pulls -f head=... -f base=main -F body=@file`).
9. If a scenario crashes (bos has a known disconnected-map history), record it
   (exit code, log tail), DO NOT retry more than once, move on to the next map.
10. SSH to the server only for read-only monitoring if needed; host comes from
    `.remote_host` via run_remote.sh only.

## Keep-alive protocol (this is how you run "in infinity")

- At the very start run: `bash ~/.claude/hooks/keepalive-ctl.sh arm 720 300`
  (12h window, 300 revives). NEVER disarm during the night (absolute rule).
- Launch every run_remote via Bash with `run_in_background: true`. When the
  completion notification or a watchdog revive wakes you: pull/parse results,
  write them down, launch the NEXT run immediately. Poll heartbeats no more often
  than every ~2 minutes (`tail` the task output file); no sleeps longer than 120s.
- If a run dies because the session was interrupted, salvage finished cells from
  `logs/out/*.json` on the server (pull first) before rerunning — only rerun the
  missing cells.
- Never stop with work in flight. If truly blocked (server unreachable after 2
  retries 30-60s apart), write a status file
  `loop_ideas/night_2026-07-04_planner_throttle/BLOCKED.md` with details, then wait
  and retry every ~10 min via short sleeps.

## Sweep plan (adapt based on results, keep the order — risk first)

**Phase 1 — coarse fraction sweep, retreat=1 (the locally-validated mode):**
per map, cells = `FRACTION={1.0, 0.95, 0.9, 0.8, 0.7}` × `RETREAT=1`:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners "EPIBTX(3)" \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances ENABLE \
    --env-sweep LORR_EPIBTX_THROTTLE_FRACTION=1.0,0.95,0.9,0.8,0.7 \
    --executor-env LORR_EPIBTX_THROTTLE_RETREAT=1 \
    --steps 10000 --parallel 4 --threads 16 --build-jobs 64
```
Then the same sweep for `--scenario iron`, then `--scenario bos` (both p4×t16),
then `--scenario orz` with `--parallel 1 --threads 16`. Four serial run_remote
invocations total. Expectations to check against: orz/bos (dense, congestion-bound)
should peak below 1.0; fulfill/iron are movement-bound — expect flat/minus (that's
a valid negative, record it).

**Phase 2 — refine per map that showed a peak:** around best fraction f*:
- second axis: `RETREAT={0,1}` × `POWER_SCALE={0,1.0}` at f* (skip forbidden combo);
- orz extra cell: `LORR_THROTTLE_PARKING_MIN_SCORE=1` at f*+retreat=1 (rooms → more parkings);
- if the peak is at an edge (0.7), extend downward {0.6, 0.5} with retreat=1 only.

**Phase 3 — confirm:** second identical run for each per-map winner AND its control.
Verdict per map: real plus (outside noise) / flat / minus.

**Phase 4 — dense regression check:** one dense-group cell of the best global
setting (`--scenario dense --parallel 64 --threads 1`) to check small maps don't
regress. Then proceed to Part 2.

---

## Part 2 mission — S-track: scheduler-side throttle (start when Part 1 is done)

Switch tracks entirely. S-track = we ship ONLY the scheduler; planner and executor
are the stock DEFAULT ones. The only lever is WHICH agents get tasks — throttling
means NOT assigning tasks (agents without a task idle by themselves). Local
validation: **quota f=0.7 gave +37% on the congestion canary** — the strongest
local signal of the whole campaign; the server must confirm it on real maps.

**Frame (MANDATORY, known SIGSEGV without the pin):**
```
--planners DEFAULT --executors DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY \
--guidances DISABLE --executor-env LORR_PLANNER_MODE=DEFAULT
```
Sanity anchors for this frame: fulfill-A ≈ 3761, orz ≈ 2110 finished (earlier
baselines; large deviation on the f=1.0 control → something is wrong with the
frame, stop and re-check the pin before burning cells).

Knob (mechanism 1, quota): `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` (1.0 = off) —
active fleet ≤ ceil(f·N), owners/lookahead kept (anti-flap), nearest-to-task
newcomers fill the quota, the rest get task −1 (idle).

**Phase S1 — quota sweep per map** (same serial order and threading as Part 1;
orz first — it is the densest and the most promising):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario orz --planners DEFAULT --executors DEFAULT \
    --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
    --executor-env LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.9,0.8,0.7,0.625 \
    --steps 10000 --parallel 1 --threads 16 --build-jobs 64
```
Then bos, then fulfill-A fulfill-B, then iron (p4×t16 each). Expectations:
peak at 0.8-0.9 on orz/bos (congestion-bound); flat/slight minus on iron/fulfill
(movement-bound — quota cuts linearly). Both outcomes are results.

**Phase S2 — SJF axis in the same frame** (cheap, independent; hypothesis №1 of
todo/26 — task-length spread ×6 on orz): add to the quota winner map(s):
`--env-sweep LORR_TOPK_HUNGARIAN_TASK_METRIC_WEIGHT=1,2,4` (8 is forbidden —
local starvation of long tasks). fulfill control mandatory.

**Phase S3 — refine + confirm:** refine around the peak fraction if any
(e.g. {0.85, 0.75}); second identical run for winners + controls; per-map verdict.
If the orz/bos peak confirms outside noise — mark it in the report as an
IMMEDIATE S-track submit candidate (it is a cheap clean lever).

**Do NOT run** `LORR_SCHEDULER_THROTTLE_STUCK_*` zones with `_PARK_OWNERS=1`
(no global-jam guard on scheduler side — local −89% collapse). Plain stuck-zones
(zone=16, MIN high: 8-12, TICKS ≥ 2×action_cost of the scenario) are allowed only
if everything else is done and night remains.

Bookkeeping for Part 2 goes to the SCHEDULER component:
`solution/readme/scheduler/baselines.md` + `solution/readme/scheduler/results.md`;
archive `bench_results/2026-07-04_strack_quota_bigmaps/`. Separate branch
`scheduling-<next-free-N>/strack-quota-big-maps` + separate PR (one branch = one
research).

---

## Part 3 fallback — if both parts are done and night remains

Zero-code risk-removal benches from `solution/readme/todo/27_zero_code_benches.md`,
in this order: (1) ST-construct validation on orz/iron/bos
(`--env-sweep LORR_PEPIBTX_ST_CONSTRUCT=0,1`, PEPIBTX_LNS — closes a live submit
risk), (2) LNS-01 planner triple on fulfill (PEPIBTX vs PEPIBTX_LNS vs EPIBTX_LNS).
Same bookkeeping discipline (planner component).

## Bookkeeping — INCREMENTAL, BLOCKING (this is a hard rule, not a suggestion)

**Gate: you may NOT launch the next run until the previous run's results are
parsed, written down and committed.** Nothing is "written at the end" — if the
session dies at 4am, everything done so far must already be on disk and committed.
Concretely, after EVERY batch, in this order:

1. Parse the CSV → per-cell table (scenario × setting × finished, vs in-run control).
2. Archive the CSV: `bench_results/2026-07-04_epibtx_throttle_bigmaps/<batch>.csv`
   (Part 2: `bench_results/2026-07-04_strack_quota_bigmaps/`).
3. Append rows to the component baselines file with FULL config axes
   (Part 1: `solution/readme/planners/baselines_solvers.md`;
   Part 2: `solution/readme/scheduler/baselines.md`).
4. Append the batch section (commands + table + interim verdict with the reason)
   to the component `results.md` — mark `[ночь, промежуточно]`, refine wording
   later, but numbers land NOW.
5. Update `loop_ideas/night_2026-07-04_planner_throttle/LOG.md` (one timestamped
   line per event: launched / parsed / verdict / anomaly) and the live
   `MORNING_REPORT.md` (see below).
6. `git commit` (branch only). Then — and only then — launch the next run.

`MORNING_REPORT.md` is a LIVE document: create it with the skeleton (both parts'
empty tables + "status: running") as the very first action of the campaign, and
update its tables after every batch. The morning version is just the final edit
of a file that was correct all night.

## Morning deliverable

`loop_ideas/night_2026-07-04_planner_throttle/MORNING_REPORT.md`:
- Part 1 table: map × best planner-throttle setting × delta vs control × noise status;
- Part 2 table: map × best quota fraction (+SJF) × delta vs control × noise status;
- per-map verdicts, the "scheduler vs planner throttle" comparison where both ran;
- what was NOT run and why; both PR links ([Submit]/[negative]/[in process] per
  project rules); the single most important next step.

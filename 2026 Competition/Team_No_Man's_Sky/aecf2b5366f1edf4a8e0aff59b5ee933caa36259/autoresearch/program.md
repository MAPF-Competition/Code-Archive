# LORR26 Autoresearch Program

This file is the operating protocol for autonomous research runs in this
repository. It adapts the `karpathy/autoresearch` idea to LORR26: the agent
does not run local training; it edits scoped project code, runs remote
benchmarks through the existing runner, and syncs durable conclusions into the
LLM wiki.

## Setup

Before a run starts:

1. Read repository rules:
   - `AGENTS.md`
   - `solution/CLAUDE.md`
   - `wiki/README.md`
   - `wiki/PROTOCOL.md`
   - `wiki/experiments/negative_results.md`
2. Agree on a run tag and focus, for example `jun7-epibtx-narrow` and
   `EPIBTX narrow maps`.
3. Create a fresh branch from `main`:

```bash
git switch main
git pull origin main
git switch -c autoresearch/<tag>
```

4. Create `autoresearch/runs/<tag>/run_manifest.md`.
5. Create `autoresearch/runs/<tag>/results.tsv` with this header:

```tsv
iter	hypothesis_id	commit	status	metric_delta_pct	worst_regression_pct	command	evidence	result	reason	next_check
```

Run artifacts under `autoresearch/runs/<tag>/` are operational logs. They are
ignored by git by default. Durable claims and selected raw artifacts must be
copied into `wiki/` only when they matter.

Prefer creating the manifest and ledger with:

```bash
python3 scripts/autoresearch_init.py <tag> \
    --focus "<focus>"
```

This uses the default `dense` profile. Override the profile only when the user
or the focus requires it:

```bash
python3 scripts/autoresearch_init.py <tag> \
    --focus "<focus>" \
    --profile tunnel
```

The init tool writes the resolved editable paths, benchmark command, metric,
acceptance threshold, and regression guard into the manifest. Then run:

```bash
python3 scripts/autoresearch_validate.py autoresearch/runs/<tag>
```

## Modes

### Directed Mode

Default mode. The user provides a focus such as:

- `EPIBTX narrow maps`
- `rand-A gap`
- `iron stability`
- `scheduler sweep`
- `executor PRIORITY_TPG`

The agent chooses concrete hypotheses only inside that focus.

### Self-Directed Mode

Use only when the user explicitly asks the agent to choose the direction.

The agent must read the wiki, rank open gaps by expected impact, novelty, risk,
and benchmark cost, then write the chosen focus into
`autoresearch/runs/<tag>/run_manifest.md` before editing code.

## Run Manifest

Each run manifest must contain:

```md
# Autoresearch Run <tag>

- Mode:
- User focus:
- Profile:
- Branch:
- Base commit:
- Editable paths:
- Forbidden changes:
- Primary benchmark command:
- Confirmation benchmark command:
- Primary metric:
- Acceptance threshold:
- Regression guard:
- Wiki pages read:
- Negative hypotheses checked:
```

## Hard Rules

- Do not compile or run `lifelong` locally.
- Do not run local `cmake`, `make`, `cmake --build`, `compile.sh`, or local
  benchmark binaries.
- Use only `./scripts/run_remote.sh` for builds, tests, and benchmarks.
- Do not change benchmark or evaluation code to improve the metric.
- Do not implement map-type-specific planner dispatch unless the user explicitly
  authorizes that policy change.
- Do not trust wiki or docs over code. For current config, re-open code.
- Keep one hypothesis per candidate change.
- Keep rejected ideas documented so they are not repeated.

## Benchmark Pattern

The baseline and candidate commands must be identical except for the code under
test or explicitly recorded environment variables.

For current `kDefaults`, prefer not passing `--planners`, `--schedulers`,
`--guidances`, or `--executors`, because `CONFIG` means "use `config.hpp`".

Default `dense` profile:

```bash
./scripts/run_remote.sh bench --scenario dense --threads 1 --parallel 1 --no-analyze
```

Default `dense`, `simple`, `tunnel`, and `iron` profiles use:

- editable paths: `solution/src,solution/include`
- primary metric: `finished tasks`
- acceptance threshold: `+1.0%`
- regression guard: maximum `2.0%` per-scenario regression magnitude
- threading: `--threads 1 --parallel 1`
- analysis: `--no-analyze`

For combined-track micro-planner experiments, include `--combined-mode` when
`--micro-planners ENABLE` is used.

Do not assume `--scenario-group test-system` is eval-like unless the command
explicitly handles `sim_ticks`. Current `scripts/benchmark.py` defaults
`--steps` to `10000`, which can override table timings.

## Experiment Loop

Loop until the user stops the run or the run is blocked:

1. Read the run manifest, current code, `wiki/experiments/negative_results.md`,
   and relevant wiki pages.
2. Pick one hypothesis. Reuse an existing `hypothesis_id` if the idea is a
   recheck; otherwise create a new one.
3. If the hypothesis matches an existing rejected entry and its `Recheck only
   if` condition is not satisfied, skip it.
4. Edit only the allowed files.
5. Commit the candidate change.
6. Run the primary remote benchmark.
7. Score the result with `scripts/autoresearch_score.py`, for example:

```bash
python3 scripts/autoresearch_score.py <candidate.csv> \
    --baseline <baseline.csv> \
    --metric "finished tasks" \
    --higher-is-better \
    --acceptance-threshold-pct <pct> \
    --regression-guard-pct <pct>
```

8. Append one row to `autoresearch/runs/<tag>/results.tsv`.
9. If the candidate improves beyond the threshold and passes regression guards,
   keep the commit and run the confirmation benchmark if required.
10. If the candidate regresses, crashes, times out, or is inconclusive, reset
    the autoresearch branch back to the pre-candidate commit and keep the
    ledger row.
11. Sync durable conclusions into the wiki.

## Wiki Sync

Every kept result must update:

- a raw artifact under `wiki/sources/bench/<tag>/`, when the artifact is not
  already tracked elsewhere;
- one maintained page under `wiki/experiments/`, `wiki/planner/`,
  `wiki/scheduler/`, `wiki/executor/`, or `wiki/maps/`;
- `wiki/log.md`.

Every distinct rejected hypothesis must update:

- `wiki/experiments/negative_results.md`;
- `wiki/log.md`, if the wiki page changed.

After wiki edits, run:

```bash
python3 scripts/wiki_lint.py
python3 scripts/autoresearch_validate.py autoresearch/runs/<tag>
```

## Negative Result Format

Use this shape in `wiki/experiments/negative_results.md`:

```md
## H-COMPONENT-SHORT-001 - Short Title

- Status: rejected
- As of:
- Scope:
- Hypothesis:
- Evidence:
- Result:
- Reason:
- Recheck only if:
- Next check:
```

## Acceptance Guidance

Single-run screens are allowed for cheap filtering, but a candidate should not
be treated as shippable from one noisy run.

Use a confirmation run or median when:

- the change touches shared planner, scheduler, or executor behavior;
- the screen win is small;
- one family improves while another regresses;
- the result would change `kDefaults`;
- the result updates a high-impact wiki claim.

Record inconclusive results as inconclusive, not as wins.

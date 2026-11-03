# Online Postmortem Template

This postmortem must cover exactly one online submission and exactly one hypothesis. Do not propose more than one next algorithmic change.

## Submission identity

- Date UTC:
- Branch:
- Git SHA:
- Candidate:
- Enabled modules:
- Local gate artifact path:
- Local gate decision: `PASS_SUBMIT_CANDIDATE` / `PASS_SUBMIT_PARITY_ONLY` / `NO_SUBMIT`
- Online score:

## Single hypothesis

State the one hypothesis this submission was intended to validate.

## Per-instance online ratios

| Instance | Online tasks | Baseline/previous tasks | Ratio | Local expected ratio | Residual | Notes |
|---|---:|---:|---:|---:|---:|---|
|  |  |  |  |  |  |  |

## Likely failed or validated bucket

Identify the most likely bucket using visible evidence only: domain, agent scale, runtime behavior, delay symptoms, staged-action emptiness, STOP rate, or other local metrics. Mark unknowns explicitly.

## Predictive local metrics

List the local metrics that predicted or failed to predict the online result: scheduler/planner/executor runtime, fallback counts, staged-action empty rate, mean staged length, GO/STOP rate, delayed/free-agent/open-task metrics, and residual-adjusted ratios.

## Decision

Choose exactly one:

- Keep: candidate remains enabled for the same bucket.
- Narrow: candidate remains enabled only for a smaller validated bucket.
- Revert: candidate is disabled; use baseline.
- Retest: parity or measurement issue requires one more controlled validation.

## Residual update

- Residual bucket key, for example `domain:maze` or `case:<id>`:
- Old residual:
- New residual:
- Reason:

## Next single hypothesis

State at most one next algorithmic change. If more than one change is needed, split it into separate future submissions.

# Online Submission Log

Online submissions are calibration artifacts. Each submission should answer one question, such as whether a parity build matches baseline online or whether one guarded candidate helps one validated bucket. Do not use the online evaluator for blind search.

The machine-readable log is `experiments/online_results.csv`. It is header-only until real online rows are entered. Use:

```bash
python3 tools/update_online_log.py validate
python3 tools/update_online_log.py add \
  --branch <branch> \
  --git-sha <sha> \
  --candidate <candidate> \
  --enabled-modules <modules> \
  --local-gate PASS_SUBMIT_CANDIDATE \
  --online-score <score-or-N/A> \
  --instance-id <instance> \
  --online-tasks <tasks> \
  --baseline-or-prev-tasks <comparison_tasks> \
  --notes "<one hypothesis>"
```

Fields:

| Field | Meaning |
|---|---|
| `date_utc` | UTC timestamp of the logged row. |
| `submission_id` | Optional evaluator/submission identifier. |
| `branch` | Submitted branch. |
| `git_sha` | Submitted commit. |
| `candidate` | Candidate or parity label. |
| `enabled_modules` | Comma-separated enabled modules, for example `baseline`, `scheduler_fast_v1`, or `metrics_off`. |
| `local_gate` | One of `PASS_SUBMIT_CANDIDATE`, `PASS_SUBMIT_PARITY_ONLY`, `NO_SUBMIT`. |
| `online_score` | Overall evaluator score, or `N/A` if unavailable. |
| `instance_id` | Online instance identifier or visible label. |
| `online_tasks` | Completed tasks for this row. |
| `baseline_or_prev_tasks` | Baseline/parity/previous comparison completed tasks. |
| `ratio` | Computed as `online_tasks / max(1, baseline_or_prev_tasks)`. |
| `notes` | Short note tying the row to the single hypothesis. |

After adding rows, update `docs/ONLINE_POSTMORTEM_TEMPLATE.md` for the submission and adjust `configs/gates/residuals.json` only when the online-local residual is negative or when a bucket should become more conservative.

## Recorded submissions

| Submission ID | Date | Commit | Track | Status | Total Tasks | Total Score | Interpretation |
|---|---|---|---|---|---:|---:|---|
| `6a3affedba2a6c38b7db98c1` | 2026-06-23 | `9090b4d83b7befd8b074688c08835835b50ee140` | Main Combined | Succeed | 65340 | 4.206 | Default/no-env online anchor; reported above baseline, but not a `submit_v1_scheduler_guarded` activation. |
| `6a3bafc7fd88f59fbb18eb59` | 2026-06-24 | `d2f5676d2900b092da42d2f83bf0d375d9e7244b` | Main Combined | Succeed | 67687 | 4.100 | True guarded scheduler probe. Tasks increased, score decreased, and invalid schedules appeared on maze/room; narrow to city/random before retest. |
| `6a3c101ffd88f59fbb1a5245` | 2026-06-24 | `20406b6988854725a93e1bf2234bd8a37f277887` | Main Combined | Succeed | 66298 | 4.068 | City/random narrowed probe. Warnings cleared, but score fell further; random was positive and city was negative, so narrow to random-only before retest. |
| `6a3cd456fd88f59fbb1be4fc` | 2026-06-25 | `1b8925ea33d6c941bdfc99630e0e63b256da7af0` | Main Combined | Succeed | 68217 | 4.223 | First random-only probe. Best single score so far and no warnings, but required an unchanged repeat before trust. |
| `6a3d43defd88f59fbb1dd8aa` | 2026-06-25 | `1b8925ea33d6c941bdfc99630e0e63b256da7af0` | Main Combined | Succeed | 65949 | 4.153 | Unchanged random-only repeat. No warnings, but score fell below anchor and `rand-A` regressed; do not resubmit v3 unchanged. |
| `6a3db406fd88f59fbb1ff512` | 2026-06-26 | `b88403d4680998cfad7f707ff908106b709d4ea7` | Main Combined | Succeed | 68136 | 4.067 | Random cost-safe v4. No warnings, but score was far below anchor and `rand-A` regressed strongly; stop online probing `scheduler_fast_v1`. |
| `6a3e51e1fd88f59fbb222c35` | 2026-06-26 | `3676e452759265bd1de5897c0198c632c43a9c42` | Main Combined | Succeed | 26356 | 2.580 | Time-budget 10 ms v5. Catastrophic task/score collapse on city and warehouse-style maps; do not submit v5 or v6. |

See `docs/online_submissions/` for raw map tables and analysis.

Analyze one online result as calibration, not as blind search.

Inputs to inspect:
- `gate_report.md` and `gate_summary.json` for the submitted run.
- `experiments/online_results.csv` rows for the submission.
- Metrics JSONL summaries when available.
- Candidate config and enabled modules.

Required output:
- The single hypothesis that was tested.
- Likely failed or validated bucket.
- Local metrics that predicted the online result and metrics that failed to predict it.
- Decision: keep, narrow, revert, or retest.
- Residual update proposal for `configs/gates/residuals.json`, using negative residuals when online is worse than local.
- The next single hypothesis.

Forbidden:
- Do not propose more than one algorithmic change.
- Do not recommend keeping an unguarded candidate.
- Do not use online results to justify broad blind search.
- When uncertain, return baseline.

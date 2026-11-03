Improve the experiment harness without changing solver behavior.

Implement only standard-library tooling that runs paired baseline/candidate experiments, parses results, computes ratios, and writes schema-compatible experiment artifacts. Baseline and candidate must run on the same configured cases. Missing or malformed outputs must be invalid, not fabricated scores.

Acceptance:
- Help works for all tools.
- Parser tests cover valid and invalid outputs.
- Paired stats produce ratio, delta, log-ratio, domain grouping, and runtime ratio.
- Gate reports hard failures and one of the allowed pre-submit decisions when residual/status integration exists.

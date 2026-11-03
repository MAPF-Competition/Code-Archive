# AGENTS.md

This repository is for League of Robot Runners optimization work. Treat it as an optimization system with release-quality governance, not as a one-off solver experiment.

## Hard rules

1. **Protected Start-Kit files must never be modified.** Follow `Evaluation_Environment.md` and the official competition instructions. If a path is listed as protected or unmodifiable for any relevant track, do not edit it and do not work around the restriction indirectly.
2. **Do not alter competition infrastructure behavior except through allowed public APIs.** Timing, input/output, evaluator behavior, `SharedEnvironment` internals, task pool data, simulator data, and default component behavior must not be altered, spoofed, overridden, or distorted except through allowed public APIs for the selected track.
3. **Baseline-first behavior is mandatory.** Every future candidate change must have a safe fallback to the default behavior. When a candidate is unavailable, uncertain, invalid, slow, or outside its validated operating envelope, return baseline behavior.
4. **No-env behavior must remain baseline-parity.** A default build with no special environment variables must behave like the default/baseline implementation unless the branch name and repository docs explicitly declare candidate behavior.
5. **Runtime logging and metrics must be off by default.** Instrumentation must be opt-in and must not slow online evaluation when disabled.
6. **No network dependencies.** The evaluation environment may have no internet access. Do not add runtime network calls or dependencies that require network access.
7. **Avoid Python dependencies beyond the standard library.** New Python tooling should use the standard library unless a non-standard dependency is strictly necessary, documented, and already available in the evaluation environment.
8. **Keep PRs small and single-hypothesis.** Each PR should test one main idea. For optimization work, prioritize scheduler and time-budget experiments before planner or executor replacement.

## Mergeability requirements

A change is not mergeable unless all applicable checks pass:

- `./compile.sh` succeeds.
- Relevant tests build and pass when available.
- Example or smoke runs pass when available.
- Paired gate evidence is attached when the paired benchmark harness exists.
- `tools/protected_diff_check.py` passes against the configured baseline reference when comparison data is available.
- Any candidate branch documents how to disable the candidate and how fallback to default behavior is reached.

## Review severity guidance

- **P0:** Any no-env/default behavior difference from baseline unless explicitly documented as candidate behavior by branch and docs.
- **P0:** Any protected-file change or any indirect interference with protected Start-Kit functionality.
- **P0:** Unsafe executor semantics, including route changes, staged-action prefix violations, dependency-order violations, or GO/STOP changes without a proven default fallback.
- **P1:** Missing paired benchmark evidence once the harness exists.

## Final optimization principle

Optimize for not regressing the baseline. Improvements must be optional, measured, reversible, and guarded. When uncertain, return baseline.

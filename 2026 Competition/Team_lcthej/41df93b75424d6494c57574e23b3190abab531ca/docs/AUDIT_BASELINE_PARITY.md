# Baseline-Parity Audit

This audit records Batch 1 findings from the uploaded repository snapshot. It inspected real repo-root-relative paths only, including `CMakeLists.txt`, `compile.sh`, `sillm/`, `src/`, `inc/`, `Evaluation_Environment.md`, README/submission documents, `apt.txt`, `pip.txt`, and `tests/`.

## Summary

| Area | Finding | Risk | Batch 1 action |
| --- | --- | --- | --- |
| Default-enabled experimental paths | `sillm/lorr_online.cpp` made `onlineEnabled()` default to true through `envFlagEnabled("LORR_SILLM_ENABLE", true)`. | No-env runs could use experimental SILLM instead of default components on instances within SILLM safety caps. | Changed SILLM to opt-in only. |
| Environment-variable defaults | `sillm/online_config.cpp` initialized `cfg.enabled` with `envFlagEnabled("LORR_SILLM_ENABLE", true)`. | SILLM config and dispatch disagreed with baseline-first default expectations. | Changed config default to opt-in only. |
| SILLM documentation | `sillm/README_lorr_online_integration.md` stated that SILLM mode was enabled by default and that `LORR_SILLM_DISABLE=1` restored baseline behavior. | Documentation encouraged default-enabled candidate behavior. | Updated documentation to state SILLM is disabled by default and enabled only with `LORR_SILLM_ENABLE=1`. |
| Build flags | `CMakeLists.txt` contained `set(CMAKE_CXX_FLAGS_RELEASE "-O1 -DNDEBUG")`. | `-O1` is an obviously harmful Release default for a runtime-sensitive online solver. | Changed exact flag to `-O3 -DNDEBUG`; no `-march=native`, LTO, PGO, or other nonportable/aggressive flags were added. |
| SOTA paths | `src/TaskScheduler.cpp`, `src/MAPFPlanner.cpp`, and `src/Executor.cpp` dispatch to SOTA paths only when their `LORR_SOTA_*_ENABLE` variables are truthy and are disabled by default. | No default-enabled SOTA path found. | No code change in this batch. |
| Runtime logging/telemetry | `src/SotaContext.cpp` references `LORR_SOTA_TELEMETRY_PATH`; no default telemetry path was found. | Telemetry appears opt-in. | No code change in this batch. |
| Protected-file modifications | `Evaluation_Environment.md` lists unmodifiable/protected files, including simulator/core files and `default_planner/*`. The uploaded archive did not include an official upstream baseline ref, so direct protected-file modifications relative to official Start-Kit could not be verified from the archive alone. | A local diff without an upstream baseline can falsely pass. | Added `tools/protected_diff_check.py` so future checks must compare against a configured baseline ref or explicitly report that comparison is unavailable. This patch does not modify listed protected implementation files. |
| Runtime dependencies without internet | `apt.txt` lists standard build packages. `pip.txt` lists `torch`, `pybind11-global>=2.10.1`, and `numpy`. The evaluation environment may have common packages preinstalled, but extra package installation without internet can fail if a package or compatible wheel is unavailable. | Dependency installation may be fragile in no-internet Docker environments. | No dependency changes in this governance/baseline batch. Future batches should avoid adding dependencies. |
| Tests that claim parity without paired comparison | Existing `tests/*.cpp` are unit/smoke-style tests for SILLM, SOTA, delay generation, and planner behavior. No test or script claiming baseline parity or paired benchmark parity was found. | No false parity claim found; a paired harness does not exist yet. | Added only a targeted static SILLM-default check. Paired gates are out of scope for this batch. |

## Detailed SILLM findings

### `sillm/lorr_online.cpp`

Pre-patch, `onlineEnabled()` allowed no-env SILLM dispatch because `LORR_SILLM_ENABLE` defaulted to true while `LORR_SILLM_DISABLE` defaulted to false. Batch 1 changes this to require an explicit truthy `LORR_SILLM_ENABLE` and a non-truthy `LORR_SILLM_DISABLE`.

### `sillm/online_config.cpp`

Pre-patch, `loadOnlineConfig()` initialized `cfg.enabled` with the same default-enabled `LORR_SILLM_ENABLE` behavior. Batch 1 changes it to the same opt-in default used by `onlineEnabled()`.

### `sillm/README_lorr_online_integration.md`

Pre-patch, the README described SILLM as enabled by default. Batch 1 updates it to document baseline/default behavior as the no-env path and `LORR_SILLM_ENABLE=1` as the explicit opt-in.

## Checks added

- `tools/check_sillm_default_opt_in.py` statically fails if root SILLM online/config code defaults `LORR_SILLM_ENABLE` to true.
- `tools/protected_diff_check.py` parses `Evaluation_Environment.md` and compares protected paths against `--baseline-ref` or a discovered baseline ref. If comparison is impossible, it reports the limitation instead of silently passing.

## Remaining limitations

- This audit does not certify official competition compliance. The official restriction also covers indirect interference with protected functionality, which cannot be proven by local file inspection alone.
- Protected-file modification status should be rechecked with `tools/protected_diff_check.py --baseline-ref <official-or-known-good-ref>` in a git checkout that has the relevant baseline available.

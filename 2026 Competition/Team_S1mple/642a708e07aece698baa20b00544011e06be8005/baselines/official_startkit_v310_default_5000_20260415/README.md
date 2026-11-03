# Official Start-Kit v3.1.0 Default 5000-Tick Baseline

This directory preserves the official algorithm baseline used as the primary
comparison point for later optimization work on the default public Start-Kit
scenarios.

## Source

- Upstream repository: `https://github.com/MAPF-Competition/Start-Kit`
- Upstream version: `v3.1.0`
- Upstream commit: `9bc75d9dd9883de049294ab2981bf325bbe19d49`
- Local official clone used for the run:
  `/data1/yangjs/LORR26_official_startkit_v3.1.0`
- Original run output root:
  `/data1/yangjs/LORR26_official_startkit_v3.1.0/local/benchmarks/official_startkit_v310_5000_baseline_20260415`

The run used the official Start-Kit source and algorithm. It did not use the
modified algorithm from the current development workspace.

## Scope

The public upstream Start-Kit contains seven default example inputs:

- `bos`
- `fulfill`
- `iron`
- `maze`
- `orz`
- `rand`
- `room`

The hidden or split names such as `fulfill-A/B/C`, `maze-A/B`, and `room-A/B`
are not present in the public upstream repository, so they are not included in
this baseline.

## Run Parameters

```bash
./build/lifelong \
  --inputFile <official-example-input> \
  --output <case-json-output> \
  --prettyPrintJson true \
  --outputScreen 2 \
  --fileStoragePath ./local/preprocessed \
  --simulationTime 5000
```

`--outputScreen 2` was used so task and event information was available for
early/mid/late stage accounting.

## Summary

| Case | Total | Early | Mid | Late | Entry Timeouts | Planner Errors | Schedule Errors |
|---|---:|---:|---:|---:|---:|---:|---:|
| bos | 2131 | 628 | 750 | 753 | 0 | 0 | 0 |
| fulfill | 7406 | 1519 | 2695 | 3192 | 0 | 0 | 0 |
| iron | 960 | 424 | 80 | 456 | 0 | 0 | 0 |
| maze | 275 | 146 | 75 | 54 | 0 | 0 | 0 |
| orz | 1255 | 516 | 507 | 232 | 0 | 0 | 0 |
| rand | 3345 | 1138 | 1105 | 1102 | 0 | 0 | 0 |
| room | 408 | 222 | 117 | 69 | 0 | 0 | 0 |

The stage buckets for 5000-tick cases are:

- early: `0-1665`
- mid: `1666-3332`
- late: `3333-5000`

## Files

- `cases.tsv`: case list and official input mapping.
- `summary.csv` / `summary.md`: per-case total finished tasks and runtime
  metrics.
- `stage_summary.csv` / `stage_summary.md`: early/mid/late completion counts.
- `raw/*.time.txt`: wall-clock and max RSS measurements from `/usr/bin/time`.
- `json_outputs.tar.gz`: compressed official JSON outputs for audit or
  recomputing stage summaries.
- `stdout_logs.tar.gz`: compressed stdout logs from the official runs.
- `SHA256SUMS`: checksums for the preserved artifacts.

Use `stage_summary.csv` as the main machine-readable comparison target for
future optimization experiments against this official baseline.

# Experiment Infrastructure

## Directory Structure

```
experiments/
├── README.md                    # This file
├── manifests/                   # Per-experiment manifests (JSON)
│   └── 2026-03-27-shadow-gb-v0.json
├── checkpoints/                 # Metric checkpoints (JSON)
│   └── runtime-v1-stable.json
└── models/                      # Frozen model weights
    └── gb_v0_success.bin        # GB n=50 for shadow inference
```

## Experiment Lanes

| Lane | Purpose | Allowed |
|------|---------|---------|
| **stable** | Runtime policy (V1) | Default ON in main |
| **shadow** | Inference logging only | No state changes, no task override |
| **ab** | High-confidence override only | Single flag, < 20% of decisions |
| **full** | Complete replacement | Requires all prior lanes to pass |

Promotion: stable → shadow → ab → full. Never skip lanes.

## Promotion Rules

1. Unit tests pass
2. quick suite pass (random + warehouse)
3. 3-run mean >= current stable mean
4. No regression on any map
5. Metric checkpoint saved
6. Then and only then: merge to main with flag ON

## Rollback

Flag OFF, not code deletion. Code stays for dataset collection.

## Manifest Schema

```json
{
  "experiment": "shadow-gb-v0",
  "date": "2026-03-27",
  "git_sha": "abc123",
  "branch": "main",
  "lane": "shadow",
  "flags": {"SHADOW_GB_INFERENCE": true},
  "model_version": "gb_v0_success",
  "dataset_version": "20seeds_warehouse_1000t",
  "seeds": [1,2,...,20],
  "suite": "quick",
  "results": {
    "warehouse": {"mean": 454, "std": 9, "runs": [444,455,462]},
    "random": {"mean": 91, "runs": [90,91,93]}
  },
  "promotion": "shadow"
}
```

## Checkpoint Naming

- `runtime-v1-stable` — current production baseline
- `shadow-gb-v0` — first shadow model
- `ab-gb-v0-highconf` — high-confidence override experiment
- `full-gb-v0-rerank` — full replacement experiment

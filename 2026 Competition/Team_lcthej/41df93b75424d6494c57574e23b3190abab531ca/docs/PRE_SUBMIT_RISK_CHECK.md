# Pre-Submit Risk Check

Run this check before creating an online submission:

```bash
python3 tools/pre_submit_risk_check.py
```

It blocks runtime defaults that match already-failed online candidate patterns:

- `scheduler_fast_v1` enabled by default;
- `time_budget_v1` scheduler caps at 10 ms or lower.

To check a candidate config before using it in local matrices or manual submission packaging:

```bash
python3 tools/pre_submit_risk_check.py \
  --candidate-config configs/candidates/<candidate>.yaml
```

This tool is intentionally conservative. It does not claim a branch is good; it only prevents rerunning candidate patterns that online evaluation has already rejected.

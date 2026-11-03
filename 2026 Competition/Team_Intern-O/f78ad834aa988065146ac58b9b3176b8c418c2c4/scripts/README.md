# scripts/

Standalone tools for the LoRR 2026 submission cycle.

## leaderboard_diff.py

Per-map score diff between two LoRR submissions. Stdlib only (no PyYAML).

Per audit verdict 2026-04-27 — Agent 1 (Evaluation Reader). Reads two
YAML score-breakdowns and surfaces per-map deltas, an iron-first
highlight, warehouse parity check, regression list, and a triage
recommendation matched to the observed delta pattern.

### Usage

```
python3 scripts/leaderboard_diff.py \
    scripts/samples/sub3_fc0a449.yaml \
    scripts/samples/sub5_f031932.yaml
```

### Sanity check (zero diff)

Compare submission #3 with itself — expect all-flat verdicts and a
"no change" triage line:

```
python3 scripts/leaderboard_diff.py \
    scripts/samples/sub3_fc0a449.yaml \
    scripts/samples/sub3_fc0a449.yaml
```

### Capturing a new submission

1. Copy `scripts/samples/sub_template.yaml` to
   `scripts/samples/sub<N>_<short-sha>.yaml`.
2. Paste the dashboard's per-map breakdown into the `maps:` block.
3. Set `submission_id`, `commit`, and `total`.
4. Diff against the prior submission's YAML.

### YAML shape

The accepted YAML is intentionally narrow (the parser is ~80 lines of
stdlib code):

```yaml
submission_id: <id>
commit: <short-sha>
total: <float>
maps:
  <map-name>: { tasks: <int>, score: <float> }
  ...
```

Top-level scalars only, one nested mapping (`maps:`), inline-flow
children. No lists, no multi-line strings.

### Verdict thresholds

Per-map score-delta classification:

| Δ score             | Verdict           |
|---------------------|-------------------|
| `≥ +0.20`           | 🚀 big jump       |
| `+0.05 .. +0.20`    | 🟢 improved       |
| `−0.05 .. +0.05`    | ⚪ flat           |
| `−0.20 .. −0.05`    | 🔴 regressed      |
| `≤ −0.20`           | 💥 big regression |

Regression list cutoff: any map with Δ score `< −0.02` is flagged.

Warehouse parity check covers `fulfill-A`, `fulfill-B`, `fulfill-C`;
verdict is `regressed` if any of the three has Δ score `≤ −0.05`.

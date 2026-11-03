# Autoresearch

This directory contains the LORR26 autoresearch protocol.

- [program.md](program.md) is the agent operating template.
- `runs/` is for per-run ledgers and temporary artifacts. It is ignored by git
  except for its README.

Durable experiment conclusions belong in the LLM wiki, not in this directory.

Quick start:

```bash
python3 scripts/autoresearch_init.py <tag> --focus "<focus>"
```

This uses the default `dense` profile: `solution/src,solution/include`,
`finished tasks`, `+1.0%` acceptance threshold, `2.0%` per-scenario regression
guard, and this primary benchmark:

```bash
./scripts/run_remote.sh bench --scenario dense --threads 1 --parallel 1 --no-analyze
```

Useful tools:

- `python3 scripts/autoresearch_init.py ...` creates a run manifest and
  `results.tsv` with the required schema.
- `python3 scripts/autoresearch_score.py ...` summarizes benchmark CSV files
  and can emit a keep/discard/crash/inconclusive decision.
- `python3 scripts/autoresearch_validate.py autoresearch/runs/<tag>` checks
  the run manifest, ledger, and basic wiki-sync hygiene.

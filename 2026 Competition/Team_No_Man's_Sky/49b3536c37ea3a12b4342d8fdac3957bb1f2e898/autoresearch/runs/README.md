# Autoresearch Runs

Per-run ledgers live here as `autoresearch/runs/<tag>/`.

Expected files per run:

- `run_manifest.md`
- `results.tsv`
- optional copied command output snippets or local notes

This directory is ignored by git except for this README. Durable raw benchmark
artifacts should be copied to `wiki/sources/bench/<tag>/` when they matter.

Use `python3 scripts/autoresearch_validate.py autoresearch/runs/<tag>` before
calling a run ledger complete.

# AGENTS.md - Research Wiki

This directory uses the LLM Wiki workflow.

## Required Reading

1. [PROTOCOL.md](PROTOCOL.md)
2. [README.md](README.md)
3. [current_state.md](current_state.md)
4. [claims.md](claims.md)
5. [contradictions.md](contradictions.md)

## Rules

- Keep raw sources and maintained synthesis separate.
- Do not treat archived synthesis pages as current truth without checking code
  and newer benchmark evidence.
- Mark stale or contradicted claims explicitly instead of deleting history.
- Update [log.md](log.md) whenever you ingest a new research artifact or change
  the wiki structure.
- Run the local markdown link lint after edits:

```bash
python3 ../scripts/wiki_lint.py
```

The lint is read-only and safe. It does not build or benchmark the project.

## Claim Format

Use this shape for high-impact statements:

- `Status`: `current`, `stale`, `hypothesis`, `contradicted`, or `unknown`.
- `As of`: date and commit when available.
- `Evidence`: code path, benchmark artifact, archived note, or source URL.
- `Next check`: smallest verification that would change the claim.

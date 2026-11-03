# LLM Wiki Protocol

This directory is the project memory for LoRR26 research. It follows the
"LLM Wiki" pattern: raw sources are kept stable, wiki pages are concise
syntheses, and every nontrivial claim should point back to code, a benchmark,
or an archived research note.

## Roles

- `wiki/sources/` contains raw or lightly wrapped inputs: benchmark outputs, web
  notes, papers, submission snapshots, and server logs. Do not rewrite these to
  make a story cleaner.
- `wiki/` contains maintained synthesis pages. These pages are allowed to
  supersede older notes, but must say what changed and why.
- Historical `solution/research/ideas/` and `solution/research/_archive/`
  artifacts were pruned by `origin/main`; maintained wiki pages preserve their
  useful claims and stale points.
- `wiki/log.md` is append-only session history for research/wiki changes.
- `wiki/README.md` is the preferred entry point for agents.

## Claim Discipline

Every claim that can drive code or submission choices should carry:

- `Status`: `current`, `stale`, `hypothesis`, `contradicted`, or `unknown`.
- `As of`: date and, when possible, commit.
- `Evidence`: code path, benchmark artifact, archived research note, or source
  URL.
- `Next check`: the smallest verification that would change the claim.

When code and docs disagree, code wins. Mark the doc claim as stale or
contradicted rather than trying to reconcile it by memory.

## Ingest Workflow

1. Save the raw artifact under `wiki/sources/` when it is not already tracked
   elsewhere.
2. Add one entry to `wiki/log.md` with date, artifact, and why it matters.
3. Update only the relevant maintained pages under `wiki/`.
4. If an old idea/research note is superseded, add a short stale marker in
   `wiki/claims.md` or `wiki/contradictions.md`.
5. Run the markdown link lint:

```bash
python3 scripts/wiki_lint.py
```

## Update Rules

- Prefer short pages with stable headings over very long synthesis files.
- Do not move raw benchmark files without updating `log.md`.
- Avoid "current flagship" wording unless it has an `As of` line and points to
  `solution/src/utils/config.hpp`.
- Keep experiment results separate from recommendations. A noisy result can be
  evidence without being actionable.
- If a benchmark was inconclusive, preserve that outcome. Do not convert it
  into a weak win/loss later.

## Starting Points

- `wiki/README.md` for navigation.
- `wiki/current_state.md` for what is true on the current HEAD.
- `wiki/claims.md` for high-impact facts and hypotheses.
- `wiki/contradictions.md` for known disagreements between notes.
- [archive/README.md](archive/README.md) and [coverage.md](coverage.md) for
  older roadmap and idea taxonomy coverage.

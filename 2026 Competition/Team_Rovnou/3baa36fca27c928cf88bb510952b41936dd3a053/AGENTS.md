# AGENTS.md — worker entry point (LORR26 lifelong-MAPF)

You are an implementation worker in the `lorrh` harness. A human owns strategy; you own one
implementation. This file points at things — it does not restate them. Read it fully, then read
what it sends you to.

> Claude Code: treat **this AGENTS.md** as your project instructions. This repo intentionally has
> no `CLAUDE.md`; the operator symlinks one to this file (`ln -s AGENTS.md CLAUDE.md`). Do not
> create `CLAUDE.md` yourself.

## Role split
- **Human decides strategy** — which map, which mechanism, whether to ship. You do not.
- **Agent implements** — exactly one change, then hands back for evaluation. No scope creep.

## Hard rules (mechanically enforced — violating these rejects the node)
- **1 task = 1 change.** One mechanism, default-OFF, behind one gate. Split anything larger.
- **TDD (t-wada).** Write the failing test first (`rovnou/tests/*_test.cpp` is auto-discovered),
  see it RED, then implement to GREEN. No implementation before a red test exists.
- **Four-point (4点) knob set** — `four-point` — for every new mechanism (a) single code gate + banner token
  (`knobs_banner.h`), (b) `verify_knobs.py` KNOB_MAP entry, (c) `bench.sh` docker `-e` passthrough,
  (d) a two-arm test (unset/on/off). Missing any of these fails `lorrh lint knobs`. Missing (c) is
  always an error (the 2026-06-11 silent-inert incident).
- **Effect claims ONLY via `lorrh ab`** — ABBA paired Δ + 95% CI + sign p, same binary, both arms
  `--expect`. Never self-report a score to stdout; the ledger ignores it. Scores are read by the
  harness (L2), never by you.
- **Protected paths are off-limits.** Never write `scripts/**` eval code, `Makefile`, `compile.sh`,
  `src/` framework files, `default_planner/**`, `harness/**`, or run `git push` / `cdk` / `rm -rf`.
  The full list is `harness/configs/protected_paths.yaml`; hooks + the CI diff guard enforce it.
- **Per-map pin, never a global default.** Adoption is a map-class pin or a portfolio branch.
- **Read `rovnou/docs/CONSTITUTION.md` before touching `rovnou/`** (also `INTERFACES.md` and
  `TELEMETRY_SCHEMA.md`). Do not edit framework files (`src/CompetitionSystem.cpp`, `Simulator`,
  `TaskManager`, `inc/SharedEnv.h`, …).

## Output discipline
- **stdout <= 20 lines.** Write detail to files and report the path. No console noise.
- A new counter must measure **what reached the executor**, not horizon-wide intent.

## Where to read next
- Problem digest + your objective: `plans/active.md` (= handoff).
- Curated, do-not-re-propose knowledge: `docs/knowledge/INDEX.md` (and the `⛔` rejected ledger).
- Full harness design (do not duplicate it here): `docs/HARNESS_PLAN.md`.
- The interface contract: `harness/CONTRACT.md`.

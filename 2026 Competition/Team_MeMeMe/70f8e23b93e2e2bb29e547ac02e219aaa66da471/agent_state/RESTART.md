# RESTART — spin the LoRR agent back up from a clone (saved 2026-07-13)

Everything needed to resume the autonomous LoRR optimization loop on a fresh machine lives in THIS repo
(`LORR26_bshen95`). One `git clone` = code + agent memory + ledger + benchmark. Do the steps in order.

> Layout under `agent_state/`:
> - `memory/`    — the agent's persistent memory (MEMORY.md index + lorr-*.md). Restore to `~/.claude`.
> - `records/`   — knowledge base + ledger + checkpoint (CHECKPOINT.md, LOOP.md, COMPARE_*.md, RUN*_REPORT).
> - `scripts/`   — harness (run.py, gen26.py, parsers) + `setup_newhost.sh`.
> - `benchmark/` — the EXACT mock26 instances (maps/agents/tasks/suite.json). Do NOT regenerate (see ⚠️).

## 1. Clone + place the tree
```bash
git clone https://github.com/MAPF-COMPETITION-REPOS/LORR26_bshen95.git ~/Desktop/robotRunnner/Start-Kit
# (or clone elsewhere and set ROBOT_ROOT accordingly in step 3)
```
The agent normally works from a `robotRunnner/` root with `Start-Kit/` and `bench/` side by side. If you want
that layout back, put the cloned repo at `robotRunnner/Start-Kit` and mirror the benchmark to `robotRunnner/
bench/mock26` (or just point the harness at `agent_state/benchmark`).

## 2. Restore the agent memory (so Claude auto-loads context)
Claude reads memory from a path keyed to the project dir. Copy the snapshot there:
```bash
DEST=~/.claude/projects/-Users-$(whoami)-Desktop-robotRunnner/memory
mkdir -p "$DEST"
cp agent_state/memory/*.md "$DEST"/
```
⚠️ The folder name encodes the working-dir path (`-Users-<user>-Desktop-robotRunnner`). If you clone somewhere
else, rename that folder to match, or Claude won't pick up the memory. Verify: open a Claude session in the
working dir and confirm the MEMORY.md index shows in context.

## 2b. Enable the ECC plugin  (REQUIRED — memory-load + GateGuard + ecc:* agents depend on it)
Restoring the memory files (step 2) is inert on its own: the hook that loads them into context is part of
the **ECC plugin**. Enable it by using `agent_state/config/settings.linux.json`:
```bash
# fresh machine (no settings yet): just copy it
cp agent_state/config/settings.linux.json ~/.claude/settings.json
# OR if ~/.claude/settings.json already exists: merge only these 3 keys into it —
#   "enabledPlugins" (ecc@ecc), "extraKnownMarketplaces" (ecc git url), "env"
```
Then restart Claude Code (needs internet — ECC auto-clones from its git marketplace on launch).
Verify: a new session shows GateGuard (edits get fact-gated) AND the MEMORY.md index in context.
ECC's own data stores (`plugins/data/ecc-ecc`, `skills/learned`) are empty — nothing else to migrate.
Optional custom skills (not needed for the loop): `scp -r OLD:~/.claude/skills ~/.claude/`.

## 3. Toolchain + build
```bash
cd agent_state/scripts && chmod +x setup_newhost.sh
ROBOT_ROOT=~/Desktop/robotRunnner ./setup_newhost.sh    # brew+cmake+boost+pybind11+numpy, builds, smoke test
```
(If your tree isn't at `~/Desktop/robotRunnner`, set `ROBOT_ROOT` to the parent of `Start-Kit`.)

## 4. Resume the loop
1. Read `agent_state/records/CHECKPOINT.md` — full RUN 9 state + the §8 resume checklist.
2. Read `agent_state/records/LOOP.md` — the ledger (what's promoted/parked/triaged).
3. **Re-baseline noise on this machine first** (CHECKPOINT §4): confirm a TRUE-ISOLATION T0-vs-T0 probe gives
   ±2%, not craters, before trusting small executor effects.
4. Next lever = **E4 FLOWSTAGE** (CHECKPOINT §5) — resolve the flow-data-access blocker, implement, isolate-test.

## ⚠️ Hazards
- **Never run `scripts/gen26.py`** — it `rmtree`s the benchmark. The exact instances are in `benchmark/`; losing
  them means the recorded results are no longer comparable.
- The submission code is the two files `default_planner/default_executor.cpp` (E1/E2) + `scheduler.cpp` (c92).
  Everything under `agent_state/` is agent working-state, NOT part of the competition submission and is ignored
  by the CMake build.
- This repo is under the organizer org (`MAPF-COMPETITION-REPOS`); it is private but org admins may see it.
  `agent_state/` contains internal strategy notes — kept here by explicit choice for one-clone restart.

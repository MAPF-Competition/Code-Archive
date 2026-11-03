# MIGRATION — move the LoRR setup to a NEW MACHINE (saved 2026-07-13)

Two things must move: **(A) the Claude Code harness config** (what makes the loop/GateGuard/agents/memory
work) and **(C) the work tree** (code + benchmark). **(B)** is the toolchain, installed by
`setup_newhost.sh`. Do them in order A→C→B→D. Assumes NEW machine is also macOS on Apple Silicon and the
username stays `bshe21` with the tree at `~/Desktop/robotRunnner` (if not, see the ⚠️ notes).

Below, `OLD` = this machine, `NEW` = the target. Run the `rsync`/`scp` lines FROM whichever host can reach
the other over SSH (or use an external drive / AirDrop for the bulk tree). Replace `NEW_HOST` with the new
machine's hostname or `user@ip`.

---

## A. Claude Code harness config  (small, do this first)
These live under `~/.claude/` on OLD. Copy to the same paths on NEW:

| Copy from OLD `~/.claude/` | Why |
|---|---|
| `settings.json` | model `opus[1m]`, enabled plugins (**ecc**, frontend-design, clangd-lsp), `ECC_DISABLED_HOOKS`, `additionalDirectories:/dev`, `effortLevel:high` |
| `settings.local.json` | permission allow-list (brew, ghostty, agents…) |
| `skills/` | 5 custom skills: academic-pptx, boris, learned, quick_web_setup, repo-scan |
| `projects/-Users-bshe21-Desktop-robotRunnner/memory/` | **CRITICAL** — the LoRR memory (MEMORY.md + all lorr-*.md). Tiny, must not be lost. |

```bash
# from OLD (adjust NEW_HOST):
rsync -avz ~/.claude/settings.json ~/.claude/settings.local.json  NEW_HOST:~/.claude/
rsync -avz ~/.claude/skills/                                      NEW_HOST:~/.claude/skills/
rsync -avz "~/.claude/projects/-Users-bshe21-Desktop-robotRunnner/memory/" \
           "NEW_HOST:~/.claude/projects/-Users-bshe21-Desktop-robotRunnner/memory/"
```

- The **ecc plugin** (GateGuard, cost hooks, all the ecc:* agents) is a git marketplace
  (`github.com/affaan-m/ECC.git`) — it **auto-reinstalls** on NEW the first time Claude Code launches with
  `settings.json` present. No manual copy needed. Same for the `clangd-lsp`/`frontend-design` plugins.
- ⚠️ The memory folder name encodes the project path: `-Users-<user>-Desktop-robotRunnner`. If NEW uses a
  different username or tree location, that folder must be renamed to match NEW's path (e.g.
  `-Users-alice-work-robotRunnner`) or Claude won't load the memory. Keep username+path identical to avoid this.
- ⚠️ Do NOT copy `~/.claude/projects/.../*.jsonl` transcripts (742 MB, not needed) — only the `memory/` subdir.
- The `mattpocock` local-directory marketplace in settings is optional; ignore unless you use it.

## C. Work tree  (the bulk — code + benchmark)
`~/Desktop/robotRunnner` is 1.0 GB and is **NOT a git repo at the root**, so copy it wholesale. Skip the
regenerable heavy dirs (`Start-Kit/build` 61 MB rebuilds; `bench/bin` 190 MB of old cycle binaries — keep
only if you want the champions without rebuilding).

```bash
# from OLD — full tree minus rebuildables:
rsync -avz --exclude 'Start-Kit/build/' --exclude 'bench/_smoke_out.json' \
      ~/Desktop/robotRunnner/  NEW_HOST:~/Desktop/robotRunnner/
```
- To also carry the champion binaries (skip a rebuild-for-parity): drop the `bench/bin` from excludes (it's
  already included above). The ones that matter: `lifelong-x1` (E1 line), `lifelong-e2`, `lifelong-c92`,
  `lifelong-baseline`. But a clean rebuild on NEW is the safer source of truth.
- ⚠️ Never run `bench/gen26.py` on NEW — it `rmtree`s `bench/mock26`. The benchmark travels via the rsync above.
- `Start-Kit` IS its own git repo (with local mods to `default_executor.cpp` + `scheduler.cpp`); rsync
  preserves its `.git` and working changes. Confirm with `git -C Start-Kit status` on NEW after copy.

## B. Toolchain + build  (on NEW)
```bash
cd ~/Desktop/robotRunnner/bench
chmod +x setup_newhost.sh
./setup_newhost.sh          # installs brew+cmake+boost+pybind11+numpy, builds, smoke-tests
```
Installs the exact stack from OLD: cmake 3.27.7-ish, boost + pybind11 (brew), python3 + numpy 1.26.4, C++17.
It builds `Start-Kit/build/lifelong` and runs a one-instance CITY smoke test.

## D. Verify on NEW  (parity checklist)
1. `Start-Kit/build/lifelong` exists and the smoke test ran without crashing.
2. `git -C ~/Desktop/robotRunnner/Start-Kit status` shows the two local mods (default_executor.cpp,
   scheduler.cpp) — the E1/E2 work is intact.
3. Open a Claude Code session in `~/Desktop/robotRunnner`: it should load the LoRR memory (you'll see the
   MEMORY.md index) and the ecc plugin (GateGuard will fact-gate edits, cost tracker active).
4. `bench/CHECKPOINT.md` is present → resume RUN 9 from its §8 checklist.
5. **Re-baseline the measurement noise on NEW first** (CHECKPOINT §4/§8.2): the whole reason for the new host
   is cleaner isolation — confirm a TRUE-ISOLATION T0-vs-T0 probe gives ±2%, not the old ±100 craters,
   before trusting any E4 numbers.

---
### Quick reference — what moves where
```
OLD ~/.claude/{settings.json,settings.local.json,skills/,projects/.../memory/}  ->  NEW ~/.claude/  (§A)
OLD ~/Desktop/robotRunnner/  (minus build/)                                     ->  NEW same path   (§C)
NEW: ./bench/setup_newhost.sh                                                    ->  toolchain+build (§B)
ecc / clangd-lsp / frontend-design plugins                                       ->  auto-reinstall on launch
```

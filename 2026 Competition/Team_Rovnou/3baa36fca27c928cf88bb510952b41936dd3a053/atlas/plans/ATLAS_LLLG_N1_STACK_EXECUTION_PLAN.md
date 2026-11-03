# Atlas LLLG N1 + null-seed stacking — execution plan (revised)

## 0. Document contract
This document is an implementation plan only. It authorizes nothing by itself, changes no
production default, and is SUBORDINATE to `ATLAS_SMALLMAP_LLLG_RECOVERY_PLAN.md` (the S3b
campaign it executes a slice of) and to `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md` (rows S3,
S3b). Scope is unchanged: the two registered signatures (`maze-32-32-2`, `room-64-64-16`),
default-OFF everywhere, per-signature pin only, Atlas `certify` untouched.

This plan REVISES this session's earlier proposal ("null-seed march as the primary lever").
That proposal was written before discovering that the S3b recovery campaign had already
measured five intervention arms; the ranked levers there supersede it. The revision below is
verified, not inherited — every load-bearing claim was re-checked against code and this
session's own run receipts (section 1).

## 1. Verified ground truth (2026-07-15, receipts)
1. **The conversion point is real and is the primary lever's target.** `pibt.cpp` builds
   `Cand{guide_miss, h + turn + lane, ...}` and sorts `guide_miss` above everything
   ("it sits ABOVE everything, so it speaks on every decision" — comparator at the sort in
   `pibt_step`). A guidance path whose first step is W claims the robot's OWN cell
   (`guidance_search.cpp:80-84`), so "stay" defeats every strictly closer free neighbour
   without `h` ever being consulted. VERIFIED by reading HEAD code this session.
2. **S3 is a registered KILL on maze for profile `h5_phi8_m1`**: remote same-binary ABBA,
   8 seeds, A 270.6 vs B 73.5 (−72.84%), CI [−204.91, −189.34], 0/8, p=.0078, truth gates
   clean, engagement confirmed. The room arm of that comparison is INVALID (two source
   commits — concurrent push). Registry row read directly this session.
3. **The E3 diagnostic harness exists** (`atlas/build/diag/e3_lllg_stall_repro.cpp`, built
   binary present) and its intervention ranking is: X2 motion-only guidance restores motion
   share 0.487→0.947 and goals 101→173/185 with the ratchet GONE; X1 (guide-below-h) is the
   diagnostic fallback; X5 (collision_penalty=0) and X4 (no warm start) leave the ratchet —
   **X4 is a registered dead lever, do not re-propose**.
4. **This session's independent counters corroborate the mechanism**: on room (worktree-
   isolated, provenance closed, single seed) the run-cumulative `[ATLAS:LLLG]` ledger shows
   gfc_cert/gfc_req = 96.3% (their band: 93–97%), all cut counters zero, greused=0,
   grank = 65.5% of robot-slots — the waits are authored by guidance and granted, not forced
   by any bound.
5. **Room is not maze.** Valid single-seed room runs this session (same binary per pair,
   worktree isolation): OFF 216 / LLLG-on 243 / LLLG-on + null-seed-march 277 tasks;
   HOLD moved-share 0.24 → 0.33 with the fix; budget clean (latency_ms_max 72 of 1000,
   busy_after_deadline=0, dcut/ncut all zero). Registered room verdict: NONE yet.
6. **Narrative correction (this session's own error).** The maze forensics show window 1 is
   HEALTHY (tick-1 moving 0.975) and the collapse is a ~130-window ratchet carried by the
   fleet's physical configuration — so "window-1 bootstrap freeze" is NOT the operative
   story in production. The null-seed lever's real channel is the ~4% of path builds per
   window that take the null-seed fallback (state deviation, new task, no accepted source:
   ws counters 8,241 + 1,502 of 259,200) plus the cascade through the reservation table.
   The unit test `lllg_null_seed_bootstrap_test.cpp` pins a true bank-local property, but
   its production relevance is the fallback path, not window 1.
7. **Instrument duplication to reconcile.** HEAD already carries the N0c per-window
   `format_lllg_line` (`telemetry.h:153`, outcome-shaped); this session's probe branch
   `probe/lllg-line` carries a run-cumulative `[ATLAS:LLLG]` ledger + `LllgTelemetry::add`
   (8f4d578) and the discrimination tests (565ed75), plus the null-seed march fix (3cd6d7d).
   Both emission shapes are needed (S3b's K3 engagement gate reads a PER-WINDOW gfc band;
   run-final analysis wants the cumulative line); they must be merged, not duplicated.

## 1b. COORDINATION HALT (2026-07-15) — N1 is already implemented by a concurrent session
Executing the E0 coordination gate BEFORE any edit (as this plan requires) found that the
concurrent session holds a COMPLETE, uncommitted N0+N1 recovery in the main working tree.
Evidence (`git status --porcelain -- atlas` + `git diff`):
- `successor_generator.cpp`: the N1 guard, IDENTICAL to §E2's spec —
  `if (motion_only_guidance_ && (claimed < 0 || claimed == g.root.cell())) continue;`
- `successor_generator.h`: the `motion_only_guidance` ctor param defaulted to the profile field.
- `types.h`: `SmallLllgProfile::motion_only_guidance = true` (default ON) + derived names
  `h5_phi8_m1_mg` / `h5_phi8_m2_mg`.
- New tests: `lllg_motion_only_guidance_test.cpp` (364 lines: W-first→no preference, claim<0,
  claim==root, FW preserved, rotation preserved, ledger closes — the exact §E2 RED suite),
  `lllg_instruments_test.cpp` (435 lines, N0).
- `atlas/tools/lllg_stall_diag.cpp` (344 lines): the E3 harness promoted per N0e.
- Also modified by them: `telemetry.h`, `planner.cpp`, `lacam_search.cpp`, `pibt.h`,
  `framework_bridge_entry.cpp`, `lllg_config_gate_test.cpp`, `lllg_types_test.cpp`.

**Consequence: §E1 (instruments) and §E2 (N1) are OWNED by the concurrent session and MUST
NOT be implemented here — doing so is a guaranteed conflict on those files and a duplicate.**
This plan is therefore reduced to the parts that do not collide, listed in §2b.

## 2b. This session's non-colliding lane (revised decision)
- **HOLD S-NS until their N0/N1 land.** `local_guidance.cpp` (S-NS's file) is untouched by
  them, but S-NS needs a `SmallLllgProfile` flag and a derived profile name, and `types.h`
  is theirs right now. Rebasing S-NS onto their committed profile machinery afterwards is the
  only conflict-free path. S-NS then becomes a stacking arm (`..._mg_ns`), evaluated only if
  it beats N1 alone on the local E3 gate.
- **Independent verification (non-colliding, available now):** their N1 can be verified by
  extracting their diff read-only into an isolated worktree (never touching their tree),
  building, and running `lllg_stall_diag` + this session's discrimination/bootstrap tests to
  confirm the lever engages (motion share 0.487→~0.947) — and to give ROOM its first data.
- **Room verdict (non-colliding):** room has no valid S3 number; a worktree-isolated room
  ABBA on their N1 (once it builds) is novel evidence the registry wants.

## 2. Decision (SUPERSEDED by §1b/§2b for N1/instruments; retained for the S-NS rationale)
- **Primary lever: N1 — motion-only guided view (X2's shipped form)**, exactly as specified
  in `ATLAS_SMALLMAP_LLLG_RECOVERY_PLAN.md` §N1. It cuts the conversion point (stay-advice
  never becomes a PIBT preference) while keeping guidance authority and rotation advice.
- **Secondary lever (this session's addition): S-NS — null-seed march**, stacked ON TOP of
  N1, evaluated as its own registered arm. Rationale: it attacks wait PRODUCTION for the
  fresh-seeded ~4%/window while N1 attacks wait CONVERSION; the room single-seed pair
  (243 → 277) suggests a real effect worth one registered arm, and it is NOT X4 (warm start
  is kept; only the fallback for a robot with no reusable suffix changes from park to march).
- **Maze decides shipping; room gets its first valid verdict.** Maze is the registered KILL
  and the harder test; room is where S-NS showed its single-seed signal.

## 3. Execution nodes (each TDD, RED first; default-OFF; isolated worktree)
### E0 — coordination gate (before any edit)
- A concurrent session holds uncommitted work in `framework_bridge_entry.cpp`, `pibt.cpp`,
  and the lane-aware route campaign, and has already committed N0c-shaped instruments.
  Before every phase: `git log --oneline -3` + `git status --porcelain` on the touched
  files; all work happens in a worktree branched from a FRESH commit; commits name explicit
  paths only (`git add -A` is forbidden — this repository has already swept a concurrent
  session's work once).
- Reconcile `probe/lllg-line` with HEAD first: rebase the cumulative ledger onto HEAD's N0c
  formatter (two functions may not share a name; the cumulative one becomes
  `format_lllg_total_line` or folds into the N0c shape). The discrimination tests and the
  bootstrap test come along unchanged.

### E1 — instruments (N0 subset that gates admissibility)
- N0a: `small_lllg_plan` fills `plan.disposition` (kills the M0 `no_route` artifact).
  RED: an LLLG window's disposition has robot_count entries; no pre-seeded `kNoRoute`
  survives for a planned robot.
- N0d: split the two `held_contended` definitions (`planner.cpp` derive_hold_ledger vs
  `pibt.cpp` record_outcome) into distinctly named fields. A mixed-meaning counter is not
  admissible A/B evidence.
- Per-window `[ATLAS:LLLG]` emission (N0c wiring) + run-final cumulative line, from E0's
  reconciled formatter pair.
- Gate: unit ALL GREEN; a room smoke run prints both line shapes and the ledger closes.

### E2 — N1: motion-only guided view
- `SuccessorGenerator::build_guided_view_`: `preferred[i] = -1` unless the first guidance
  step is a MOTION whose `claimed_cell >= 0` and differs from the path root cell.
  Stay-advice becomes silence, never a claim. New derived profile name `h5_phi8_m1_mg`
  (the banner may never print a registered name for changed behavior).
- RED tests (from the recovery plan): W-first guidance yields no preference; claimed<0
  yields none; FW and rotation advice are preserved; ten identical calls byte-identical.
- Local gate (K2): E3 harness ON-R last-20 throughput >= 0.85x OFF (X2 measured 0.87).
- Engagement gate for any remote run (K3): per-window gfc_req falls from the 196–200/200
  band into the motion-only band (129–173/200) BEFORE any score is read.

### E3 — S-NS stacking arm (only after E2 passes K2 locally)
- The null-seed march (already implemented and pinned by `lllg_null_seed_bootstrap_test` on
  `probe/lllg-line@3cd6d7d`) rebased on top of E2. Its own registered arm/profile name
  (`h5_phi8_m1_mg_ns`); never folded silently into N1's arm.
- Local gate: E3 harness N1+NS >= N1 on last-20 throughput (if it does not stack locally,
  it is dropped without a remote run — one registered lever at a time).
- Budget assertion carried from this session's receipts: the seed-phase A* added ~18M
  expansions/run on room with latency_ms_max 72 of 1000 — re-assert plan_ms on maze
  (denser windows) before the effect run; the lane campaign's fb_budget=49% failure is the
  cautionary precedent for exactly this class of change.

### E4 — remote effect runs (registry rows first, worktree isolation always)
- Order: maze N1 (8 paired seeds, 3000t, `remote_abba.sh`) → maze N1+NS if maze N1 passes
  K1 → room N1 and room N1+NS (room's FIRST valid registered verdict).
- Bars (from the registry, unchanged): K1 pin needs B/A >= 1.0 with 95% paired CI above
  zero; B/A < 0.90 kills maze for the campaign; K4 closes the campaign with a ceiling if
  B/A < 0.95 after N0–N3. Truth gates: scheduleErrors=0, plannerErrors=0,
  busy_after_deadline=0, ledger closes, deadline clean, engagement per K3.
- Verdicts are PER-SIGNATURE pins. A room-only win pins room and leaves maze at the
  planner default. Nothing here may become a global default.

## 4. What this plan explicitly does NOT do
- Does not re-propose X4 (warm-start removal) — registered dead lever.
- Does not ship X1 (guide-below-h) — diagnostic fallback only, held in reserve if N1's
  RED suite exposes a case motion-only cannot express.
- Does not tune `collision_penalty` — X5 measured: the ratchet survives it.
- Does not run any effect arm before its registry row exists, before K3 engagement is
  confirmed on the ON arm, or outside worktree isolation (the room-INVALID lesson).
- Does not touch `random`/`fulfill`/`orz`: ineligible by signature; a random fix is a
  separate campaign (signature registration) and is out of scope here.

## 5. Artifacts and provenance (this session)
- `probe/lllg-line` @ a62eed1: 8f4d578 (cumulative `[ATLAS:LLLG]` + tests), 565ed75
  (wait-author discrimination test, 10 checks), 3cd6d7d (null-seed march + bootstrap test).
- Valid room single-seed runs: `results/atlas_viz/atlas_room_lllg_{off,on,probe,fix}.{json,log}`
  (off/on @ a62eed1, probe @ 8f4d578, fix @ 3cd6d7d; provenance closed, bin_sha stable,
  src_dirty=0 in every PROV line).
- The registered maze evidence and the E3 arm table live in
  `ATLAS_SMALLMAP_LLLG_RECOVERY_PLAN.md` §1–3 and the registry rows S3/S3b.

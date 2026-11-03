# FWRB26 C0a — guide break-reason taxonomy receipt

Status: measurement receipt. Behavior-neutral instrumentation; no ship claim.
Campaign: `FWRB26` node C0a (guide-failure stratification half of C0).
Instrumentation commits: `7c260ac` (pure core + test), `ee4a7ef` (GUIDELOG wiring).

## Provenance

- Run host: `ssh.almightty.org` dev box, 24 logical CPU, Linux x86_64.
- Binary: built from `ee4a7ef`; box repo later re-synced to `641451a` by a
  concurrent session, which is a strict superset containing the same taxonomy
  code, so the receipt reproduces on `641451a`.
- Single-occupancy sequential run, `LORR_GUIDE_LOG=on`, 600 ticks per map.
- Raw per-window logs frozen alongside: `orz.guidelog.txt`,
  `fulfill.guidelog.txt`, `bos.guidelog.txt` (60 guide windows each).

## What was instrumented

The shipped `[GUIDELOG]` line collapsed the serial guide loop's two early
exits into a single `deadline=` flag: the loop breaks BOTH when the wall
deadline fires (planner.cpp loop-top check) AND when one `update_traj()`
returns false, and both set `gp_deadline=true`. C0a adds `attempted=`,
`dropped=`, `failed=`, and `break=` so the two are distinguished, and further
splits a failed `update_traj()` into an A* deadline-abort (wall already spent)
vs a genuine no-path (time still remaining).

## Result (600-tick, this box)

| map | supply% | windows | non-complete | break reasons | search_failure |
|---|---:|---:|---:|---|---:|
| orz_1800 | 70.6 | 60 | 11 | all `deadline` | **0** |
| fulfill_2500 | 74.3 | 60 | 6 | all `deadline` | **0** |
| bos_600 | 100.0 | 60 | 0 | all `completed` | 0 |

Per-window `break=` attribution (from the frozen logs):

- **orz**: non-complete windows at tick 0 (×2), then periodically 40, 50, 60,
  70, 80, 90, 100, 110, 120, … — **every one `break=deadline`**. Not confined
  to boot; steady-state deadline pressure. Example: tick 0 `required=1800
  processed=824 dropped=975 failed=1 break=deadline` — one agent's A* consumed
  the remaining wall and the 975-agent tail was dropped by the deadline, not by
  a structural search failure.
- **fulfill**: non-complete windows at tick 170–220 only — the cold-BFS boot
  region — **all `break=deadline`**. Post-boot windows complete.
- **bos**: 60/60 complete, zero drops. bos has no guide-supply problem; its
  budget is pure Frank-Wolfe (consistent with the reference profile's bos guide
  supply 100%).

The `failed=1` seen inside the dropped windows are all A* deadline-aborts (the
wall was already spent when `update_traj()` returned false), which the
classifier folds into `deadline`. **Across all three maps and all windows,
`break=search_failure` count is zero.**

## Decision it settles (FWRB26 C5 consumer gate branch)

The FWRB26 plan left the repair mechanism conditional on this taxonomy:
"C0の失敗タクソノミ受領書で決める … first-failure break が犯人なら時間移譲では
直らない (break様式の修正ノードを別途起票)".

**Verdict: the supply gap is 100% deadline-bound; there is no structural
search-failure tail.** Therefore:

1. The correct C5 consumer is a **guide-budget re-split** (give guide more of
   the window when FW time shrinks) — option (a) in the FWRB26 C5 gate. A
   break-style fix node is NOT warranted and should not be filed.
2. The serial loop's first-failure `break` is immaterial here: it only ever
   fires when the wall is already spent (`break=deadline`), so replacing it
   with `continue` would change nothing — the top-of-loop deadline check would
   break the next iteration anyway.
3. orz vs fulfill differ in WHERE the deadline pressure lives: orz is
   steady-state (periodic windows throughout), fulfill is boot-concentrated
   (tick 170–220). fulfill's boot slice is REGIME26 FU-1 territory; orz's
   steady-state gap is the guide-budget re-split target.

## Caveats

- The 600-tick supply% (orz 70.6 / fulfill 74.3) is lower than the reference
  3000-tick profile (orz 90.28 / fulfill 87.46) because the big-drop boot
  windows are a larger fraction of a 600-tick run; they dilute over 3000 ticks.
  The `break=` attribution (all deadline, zero search_failure) is the
  machine- and length-independent finding and is what decides the C5 branch.
- This box is not the eval host; wall-clock per A* differs, so absolute
  supply% is not comparable to the submitted profile. Only the attribution is.

## Addendum: FW regime probe (why C5 re-split is C2-gated)

A single orz probe with `LORR_FW_LOG=on` (400 ticks, box at `641451a`, frozen as
`orz_fwprobe_641451a.log`) was run to test whether the guide-budget re-split
(FWRB26 C5) has free headroom, i.e. whether FW has slack that could be handed to
the deadline-bound guide phase.

It does not. Over 40 FW windows, `active_n=1200`:

- Boot windows (tick 0–20): FW completes its full 1200-agent single pass
  (`attempted=1200`), with high `changed` (741–1176).
- Steady state (tick 30+): FW attempts only ~30–137 of 1200 agents before
  `fw_end_time` fires — **36/40 windows are deadline-truncated**, ~90% of the
  single pass unfinished. `changed ≈ succeeded` every window, so FW is nowhere
  near convergence; it is hard deadline-starved.

Conclusion: on orz both phases are deadline-saturated — guide is deadline-bound
(C0a) and FW is deadline-bound (this addendum). A guide-share increase therefore
robs an already-truncated FW (the −50% ms-cap regime), so **C5 must not ship
before C2 frees genuine FW budget.** The canonical FWRB26 order (C2 → C5) is
confirmed empirically. A secondary read: FW's steady-state cost is dominated by
expensive per-agent A* (only ~100 searches fill the whole FW window on this
corridor map), which points the real orz lever at either C2 (converge a smaller
deterministic agent set) or FW A* expansion reduction (C0b → search), not a
re-split.

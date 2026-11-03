# Atlas Small-Map LLLG Recovery Plan
## 0. Document contract
This document is an implementation plan only. It does not authorize implementation, does not
change a production default, and does not supersede `plans/active.md`, `atlas/RULES.md`, the
measurement registry, or an owner stop decision. Parent: `ATLAS_SMALLMAP_LLLG_PORT_PLAN.md`
(the port this plan repairs). Registry: the S3 row records the measured HARM; this plan is the
S3b recovery campaign and must be registered as its own row before any effect run.

Scope is unchanged from the port: the two registered signatures (`maze-32-32-2`,
`room-64-64-16`), default-OFF everywhere, per-signature pin only, Atlas `certify` untouched.

## 1. The measured failure this plan answers
Remote same-binary paired ABBA, maze, 8 seeds, 3000t, both arms banner-asserted, all truth
gates clean (ledger/CUT/M0 closed, busy_after_deadline=0, engagement confirmed 8/8):

```text
A (LLLG off)  tasks [272,271,263,261,281,278,275,264]   mean 270.6
B (LLLG on)   tasks [ 69, 79, 76, 68, 73, 68, 78, 77]   mean  73.5
delta -197.12 (-72.84%)   95% CI [-204.91,-189.34]   0/8   p=.0078   VERDICT: HARM
```

The HARM is behavioral, not a broken run: B plans are ~87% waits (HOLD moved-share
0.785 -> 0.147 across all 8 seeds), the executor queue is empty on 81% of errand-ticks
(FLEET starved 0.180 -> 0.813), and the search is not deadline-starved (plan_ms_mean 6.2
against a 1000 ms window; busy_after_deadline=0).

The room arm of the registered comparison was INVALID (provenance gate: two source commits —
a concurrent push landed between build and run). Room has no verdict yet; it must be rerun
under worktree isolation before any room claim.

## 2. Root cause (evidence-graded)
Every link carries its grade: **[C]** confirmed by intervention or direct numbers, **[CC]**
code-confirmed and counter-consistent, **[P]** plausible-by-elimination. Sources: 8-seed remote
forensics (E1), read-only code audit (E2), a 60-window/40-robot local reproduction harness
(E3, `atlas/build/diag/e3_lllg_stall_repro.cpp`), five single-change intervention arms
(X1–X5) in isolated worktrees, and an adversarial verification pass whose corrections are
folded in below.

1. **[C] Wait-guidance is mass-produced by the guidance layer itself.** The sequential
   (Gauss-Seidel) per-robot A* over time-indexed soft reservations makes "wait for the leader,
   then follow" the cheapest plan for followers (`guidance_search.cpp:320-322`: a wait costs
   +1 where pushing through costs +2), idle/arrived robots always get terminal holds
   (`guidance_search.cpp:216-219`), and stalled-phase waits sit inside freshly REPLANNED
   paths, not kept seeds. The collision term is an amplifier, not the source: with
   `collision_penalty=0` (X5) the ratchet still forms (last-20 throughput still −55.7%;
   removing the term recovers only ~29% of late-phase damage).
2. **[C] The advice channel collapses "wait now, move later" into "stay".** Only
   `first_claimed_cell()` reaches PIBT (`successor_generator.cpp:101`), and a first-slot `W`
   claims the robot's own cell (`guidance_search.cpp:80-84`).
3. **[C] THE CONVERSION POINT: `guide_miss` outranks `h` in the PIBT candidate sort**
   (`pibt.cpp:489-492`, key built at `:356`). When guidance names the robot's own cell,
   "stay" defeats every strictly closer free neighbour without the distance ever being
   consulted; 93–97% of guided first choices certify. This is the link both fixing arms cut:
   X1 (demote guide below h) and X2 (silence stay-advice) each **eliminate the ratchet
   completely** (ON motion share 0.487 -> 0.931 / 0.947; goals 101 -> 165 / 173 of 185).
4. **[CC] Push chains and same-slot follow chains collapse under wait-guidance**
   (`pibt.cpp:505-535`, `move_check :547-562`): a wait-advised robot claims its own free cell
   immediately and never recurses, so the mechanism that keeps a dense fleet flowing is
   structurally disabled in exactly the windows that need it. Signature: `held_contended`
   ~44.5k/seed, 12.4x the control.
5. **[C] The outer search does not correct it.** OPEN is LIFO (`lacam_search.cpp:282`) and a
   horizon-reached node is selected as `open_.front()` (`:363-367`), bypassing the wait-averse
   partial order entirely: the selected plan is the guided greedy rollout (E3: 6 high-level
   nodes, 5 certified successors, every window, outcome=selected 60/60). Dedup only rejects
   the all-wait successor; a 16%-motion successor is a fresh digest every step.
6. **[C] Acceptance is unconditional and waits stage nothing.** The controller adopts any
   `complete` plan (`controller_runtime.cpp:1373-1376`); only motions enter the staged queue,
   so an 87%-wait plan drains the executor (drain ~760-810‰ vs 145‰) and throughput collapses.
7. **[C trend / P carrier] The decay is a cross-window ratchet, but the carrier is NOT the
   warm-started plan bytes.** Window 1 is healthy in every seed (tick-1 moving 0.975; HOLD
   windows 1–5 = 0.750, exactly the control's steady state), then collapses monotonically over
   the first ~130 windows to a fluctuating floor of 0.05–0.16 (partial rebounds; "monotone to
   the floor" was the adversarial pass's correction). Removing the warm start entirely (X4)
   leaves the decay intact (goals 109 vs 101) — the accepted-suffix feedback contributes only
   ~180 of ~1,500 reused slots/window (the rest is in-search parent seeding). What remains by
   elimination: the fleet's physical configuration that its own holds create (jammed 2-wide
   corridors make next window's fresh guidance A* "correctly" plan even more waits), possibly
   compounded by priority-order (errand-age) accumulation. [P] — identified by elimination,
   not yet by direct manipulation.
8. **[C] Every safety net was blind.** Liveness repair never fired (all_wait_streak_max=0 in
   all 8 B logs — a few robots always move, so the all-wait detector cannot see an 87% hold);
   and three instrument gaps hid the mechanism: GAP1 `plan.disposition` never filled, so B's
   M0 `no_route=0.769` is a pre-seeded constant artifact (`controller_runtime.cpp:561-566`,
   guard `:1396-1398`); GAP2 in-search PIBT counters retained in LllgTelemetry but never
   printed, so `[ATLAS:PIBT]` reads all-zero on B; GAP3 no per-window `[ATLAS:LLLG]` line is
   emitted at HEAD (the formatter already exists at `telemetry.h:196`; a run-final emission is
   being added as uncommitted work by a concurrent session — coordinate, do not collide).

### Rotation is exonerated
Asked directly ("did we account for rotation?"): the port is orientation-aware by design
(guidance plans over `(cell, orientation, slot)`), and three independent lines say rotation is
not this HARM:

1. B's executor-observed `turning` share FELL, 0.167 -> 0.032 — and (adversarial correction)
   this counter is executed-class, filled from the protected observation, NOT poisoned by
   GAP1, so it is direct, trustworthy evidence.
2. The trustworthy local action mix shows CR/CCR falling together with motion (34/14 ->
   10/4 per window) while W grows 64 -> ~139 of 200 — the budget is eaten by waits, not turns.
3. X2 keeps rotation advice fully active (it silences only stay-advice) and restores motion
   share to 0.947 — impossible if rotation mispricing were the cause.

The audit found no orientation-specific defect: rotations claim a neighbour cell (never the
own cell), rotated configurations pass dedup as fresh digests, and no reservation or pricing
path is orientation-buggy. The known "atlas rotates 3x per forward" finding concerns the
default planner and is orthogonal.

## 3. Can LLLG be fixed? — verdict and evidence
**Verdict: plausible and worth one bounded recovery campaign; not yet proven a win.**
Harm-removal is demonstrated by intervention; a positive delta is not. All numbers below are
the local E3 harness (60 windows, R-mode task refresh; a proxy — no executor/staged queue —
never effect evidence):

| Arm | ON motion share | goals (of OFF 185) | last-20 tput (of OFF 61) | ratchet |
|---|---:|---:|---:|---|
| baseline (shipped LLLG) | 0.487 | 101 (−45%) | 13 (−78.7%) | yes (0.74→0.30) |
| **X2 motion-only guidance** | **0.947** | **173 (−6.5%)** | 53 (−13.1%) | **gone** |
| X1 guide-below-h | 0.931 | 165 (−10.8%) | **55 (−9.8%)** | **gone** |
| X3 m=2 refinement | 0.646 | 126 (−32%) | 26 (−57.4%) | remains |
| X5 collision_penalty=0 | 0.597 | 119 (−36%) | 27 (−55.7%) | remains |
| X4 no warm start | 0.514 | 109 (−41%) | 20 (−67.2%) | remains |

Ranked levers: **X2 is the shippable form** (surgical: cuts exactly the stay-advice channel,
keeps guidance authority and rotation advice; flat W slots all run). X1 is the diagnostic
fallback (it demotes guidance to a tie-break — the port plan's own "guidance-only" caution
applies). X3 is a stacking candidate to close X2's −6.5% residual (~2x guidance cost;
plan_ms 6.2 → ~12 ms against 990 ms headroom; combination untested). X5 degrades certification
(90.8%) — not alone. **X4 is a dead lever: do not reimplement** (+8 goals of a 76-goal
deficit).

## 4. Implementation nodes (each TDD, RED first; default-OFF; new registered profile)
### N0: instruments (precondition — measurements without these are invalid)
- **N0a** `small_lllg_plan` fills `plan.disposition` (GAP1). RED: an LLLG window's
  disposition has robot_count entries and no pre-seeded `kNoRoute` survives for a planned
  robot.
- **N0b** surface the in-search PIBT counters (they are already merged into `LllgTelemetry`
  by `successor_generator.cpp:36-38`; the fix is print-side). RED: an LLLG fixture window
  prints `[ATLAS:PIBT] nodes>0`.
- **N0c** per-window `[ATLAS:LLLG]` emission next to the PIBT/HOLD lines (formatter exists at
  `telemetry.h:196`; accessors at `controller_runtime.h:471`). Fields: guidance_paths,
  replanned/terminal_hold, gfc_req/gfc_cert, seed_slots_reused, outcome. **A concurrent
  session holds uncommitted work at the same emission site (`framework_bridge_entry.cpp`
  ~1558-1565, run-final shape): coordinate before editing; per-window is this node's scope.**
- **N0d** split the two incompatible `held_contended` definitions (`planner.cpp:76-83` vs
  `pibt.cpp:446-458`) into distinctly named fields; the A/B comparison of a mixed-meaning
  counter is not admissible.
- **N0e** promote the E3 harness from `atlas/build/diag/` (gitignored) to a committed
  diagnostic under `atlas/tools/`, so every local gate below is re-derivable from the
  repository (the evidence-guard lesson).

### N1: motion-only guided view (X2's shipped form)
In `SuccessorGenerator::build_guided_view_` (`successor_generator.cpp:98-107`):
`preferred[i] = -1` unless the robot's guidance first step is a motion whose `claimed_cell`
is `>= 0` and differs from the path root cell. Stay-advice becomes silence, never a claim.
New profile key `h5_phi8_m1_mg`; the knob and eligibility are unchanged.
RED tests: W-first guidance yields no preference; claimed<0 yields none; FW and rotation
advice (both claim a neighbour) are preserved; the E3 fixture's window-50 W count stays flat
(baseline grew to ~139/200); ten identical calls byte-identical.
Local gate: E3 ON-R last-20 throughput >= 0.85x OFF (X2 measured 53/61 = 0.87).

### N2: acceptance guard + hold-streak visibility (mechanism-independent defense)
- The controller adopts an LLLG plan only if its TOTAL planned motion supply is not lower
  than the continuity path would supply; otherwise book `kContinuity` (the guard is
  measured, not assumed: count guard rejections in `[ATLAS:LLLG]`).
- **Comparator amendment (measured):** the first shipped comparator normalised per slot
  (motion share), and the diag harness measured it rejecting 53/60 healthy windows —
  LLLG's 5-slot rows carry terminal-hold padding and lost the share comparison to 4-slot
  rollout rows while supplying no fewer motions (last-20 proxy fell 53 → 47 of OFF's 61).
  The staged queue carries motions ONLY (waits are never staged), so a per-slot share is
  not an executor quantity; total motion count is. Padding is not a shortfall — only a
  lower motion count is. Ties adopt (LLLG keeps authority at equal supply).
- Liveness: a per-robot hold-streak detector (the all-wait detector provably cannot see an
  87% hold — all_wait_streak_max was 0 through the entire collapse).

### N3: m=2 stacking (only after N1 passes its local gate)
`refinement_rounds=2` on top of N1 (profile `h5_phi8_m2_mg`), targeting the −13.1% last-20
residual. Budget assertion: remote plan_ms_mean < 50 ms (currently 6.2). KILL if the residual
does not shrink by half locally or the budget bar fails.

### N4 (only if N3 is insufficient): wait-aware horizon selection
Replace `open_.front()` at horizon (`lacam_search.cpp:363-367`) with a fewest-certified-waits
selection among horizon-reached nodes. Untested; do not start it before N3's verdict.

## 5. Validation ladder
1. Local: full atlas suite green after every node; OFF-path bytes byte-identical (the port's
   golden test); the E3 harness gates above. The harness is a refresh-workload proxy without
   the executor — screening only.
2. Engagement (the knob-may-be-a-ceiling lesson, stated as ranges per the adversarial pass):
   with N1 ON, `[ATLAS:LLLG]` gfc_req must FALL from baseline 196–200/200 into the
   motion-only band (X2 measured 129–173/200). No fall — stop before measuring.
3. Remote: same-binary paired ABBA via `remote_abba.sh` (worktree isolation mandatory — the
   room collision is the receipt), maze first, then room, 8 seeds, 3000t, both arms
   banner-asserted, all truth gates.

## 6. Pre-registered ship/KILL bars
- **K1 (after N0+N1, maze):** B/A mean tasks < 0.90 kills LLLG-on-maze for this campaign.
  Pin eligibility needs B/A >= 1.0 with paired 95% CI above zero — same bar as the port plan.
- **K2 (N3):** local last-20 residual not halved, or remote plan_ms_mean > 50 ms.
- **K3 (engagement):** the gfc_req band check above, asserted before any score is read.
- **K4 (campaign):** if after N0–N3 remote maze B/A < 0.95, register "LLLG non-viable on the
  small-map class with a ceiling" and close; the residual physical-configuration ratchet
  ([P] link 7) becomes a separate research question, not a reason to iterate here.
- Room runs only after a maze verdict, and only under isolation; its prior INVALID row is
  not evidence in either direction.

## 7. Standing constraints carried forward
- X4 (warm-start removal) is registered dead — do not re-propose.
- X1 ships only as a diagnostic fallback if N1 fails review; it is the "guidance-only" shape
  the port plan already cautions about.
- The E3 harness measures a proxy; only `remote_abba.sh` numbers claim effect.
- Default remains OFF everywhere until a per-signature pin passes K1; a NULL/HARM leaves the
  current planner the default — that outcome is a valid answer, already half-expected by the
  port plan's pre-registered risks (B5 cadence, B7 room doors).

Until the owner explicitly opens N0 as an active implementation node, the status of this
document is **PLAN ONLY / NOT STARTED**.

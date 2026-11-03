# mazeroom-push — 2026-07-02: small-map ensemble + room door stack

Goal: close the maze/room gaps to field leaders (maze-A 0.79, maze-B 0.77,
room-A 0.73, room-B 0.77 of field best). NO eval submission this session.

## What shipped on this branch (base = main f13c776)

1. **DOORPEN cherry-pick** (ad6cea3, from room-doorpen): door-crossing assignment
   penalty, trip-regime gated (SHORT on / LONG off). Was stranded off main.
2. **Delay-freeze + receding-horizon ensemble** (eb7693f, tfog_planner.cpp):
   - `LORR_TFOG_DELAYFREEZE` — delayed agents pre-decided to hold their cell.
     **REFUTED** on both room regimes (short32 688 vs 744-754; room-B 982 vs band).
   - `LORR_SMALL_ENSK/ENSH/ENSJ` — K PIBT trials over H-step horizon from the same
     snapshot, argmax by end-state guide-distance, commit first num_steps of winner.
     Trial 0 = baseline rollout (no-regression floor).
3. **ENSMODE** (per-trial priority diversity: closest-first / farthest-first /
   jittered push hierarchies). This unlocked maze.
4. **Region-semaphore clock fix**: `apply_region_semaphores` gated on
   `env->curr_timestep` which is NEVER synced on the scheduler path (always 0) —
   the June-validated room-B corner cap (`LORR_SEM 0+1:24 @3000`) was dead code.
   Now reads `system_timestep`. Isolated effect: +5.8% room-B (n=3).
5. **Door-sem auto-enable in SHORT regime** (+ hoisted `doorsem_adapt`): the
   ported door light + adaptive green now arms itself on room-A-like trips.
6. **Config bakes**: maze-32-32-2.json → ENSK=16, ENSH=12, ENSMODE=1;
   room-64-64-16.json → ENSK=8, ENSH=12, ENSMODE=1 (+ existing stack).

## Validated numbers (mevspace, OMP=1, coherent instances unless noted)

| instance | base (today) | best lever mix | fully-baked validation |
|---|---|---|---|
| maze-A | 184 | K16/H12/MODE {198,199,200,203} | **201, 201** (+9.2%) |
| maze-B | 189 | K16/H12/MODE {203,208,208} | **204, 196** (+5.8%) |
| room-A-short32 (eval-A regime proxy) | 663 | doorpen→doorsem/adapt→ens {823,800} | **835, 843** (+27%) |
| room-A coherent (LONG regime) | 570 (band 531-595) | n/a (gates off by design) | 564 ✓ no regression |
| room-B | cap-dead band {1046-1120} | cap@3000 {1126-1143}; ens+MODE 1166 | **1184** (+10.6% vs band mean, > all-time best 1167) |

Field context: maze-A farm ~201 ≈ field eval best 198 (leader level if farm→eval
transfer holds); maze-B farm ~206 → expected eval ~215-225 vs field 256 (gap
narrowed, not closed); room-A eval 698 + 27% regime-faithful gain ≈ ~880 vs field
952; room-B expected ~1200 farm vs field-equivalent ~1500.

## Refuted / dead ends (don't retry)
- Delay-freeze (both room regimes) — whole-window freeze detours > cascade savings.
- H=20 lookahead on maze-B (175) — myopic end-state score misranks deep horizons.
- K=32 (flat vs K16); ENSJ jitter alone (187 vs 193).
- ENSMODE on room short32 (~neutral: {796,809} vs {823,800}) — door metering
  dominates; kept baked anyway (room-B's 1166 draw included MODE).
- Parked-agents-in-doorways hypothesis: 0 agent starts on door cells (static check).

## Farm/infra notes
- mevspace nodes.toml solo profile widened to 12×OMP1 for this wave (user OK'd;
  small-map sims are 1-core; maze proven thread-insensitive, short32 confirmed
  765@OMP1 ≈ 744@OMP4). Queue worker must run with RR_OWNER matching your runs or
  preflight thinks the box is shared (4×4).
- 12-wide load adds wall-clock jitter to planner cadence → single-run spread grew
  (maze-B plain-ens {184,185,197}); use n≥3 means.
- Binaries staged: rrb_mzroom_f13c776 (base), _doorpen, _ens1/2/3 (increments),
  **rrb_mzroom_final** (= HEAD of this branch, all bakes).

## Next
- Eval A/B when submitting resumes: this branch vs main on Combined (maze+room are
  independent per-map scores; bundle-safe per feedback_bundle_multimap_configs).
- Scheduler-track port: ensemble lives in the PLANNER (combined-only). Sched track
  gets DOORPEN/doorsem via MyScheduler (already regime-gated there).
- room-B remaining gap: completions still decay over the run (move% 25→9);
  corner cap + ens recover part; the decay mechanism itself is still open.
- maze-B remaining gap to 256: needs a better trial scorer (end-state distance is
  myopic at H>12) or genuinely stronger joint search over the window.

## Phase 2 (same day, evening): other maps + consolidation
- **Ensemble on big fleets REFUTED** (n=2 maps × 2 configs, vs same-day baselines):
  rand-A base 12152 → K4H8 6789 / K8H12 6738 (−45%); bos base 7820 → K4H8 7529 /
  K8H12 7145 (−4..−9%; all three bos arms co-ran = internally consistent).
  The ensemble is a SMALL-FLEET lever (50-200 agents). At 1500+ agents the
  K×H rollouts + flow-budget reserve degrade the plan. rand/bos keep ENSK=0
  (default) — no config change needed. Flow-reserve patch (cap 60%) is inert
  when ENSK=0; maze 200 / short32 804 sanity ✓ on the patched binary.
- **Compliance ✓** vs start-kit: only Combined-modifiable files differ.
- **Consolidation**: main already carries iron (GEO_PATCH=400 + one-way field),
  orz (cap 0.30N + closure), fulfill (OPW gate), bos configs → this branch
  (= main + maze/room wins) IS the consolidated candidate. Branch `dev` points here.
- fulfill-A (gap 0.425): eval-only executor dynamics; next-session idea = aisle
  metering (room door-sem analog for the width-1 aisles), farm-measurable via
  block% at matched config. bos (0.257): structural, delay-dominated — open.

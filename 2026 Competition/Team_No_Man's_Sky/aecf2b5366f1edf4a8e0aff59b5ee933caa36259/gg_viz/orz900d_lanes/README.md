# orz900d hand-editable lane field (lane GG) — knowledge base

## What this is
An offline, deterministic direction-field ("lane markup") generator for the orz900d map,
plus a browser editor for manual review/edits. Every free cell gets exactly one cardinal
direction (E/S/W/N). The field compiles into a GG dump loadable by the solver via
`LORR_LOAD_GG`. Everything is local: generator + PNGs + editor. No benchmarks were run;
the field is structurally validated only.

## Files & commands
- Generator: `scripts/lane_gg.py`, mode `--field-mode roadlane` (the quality pipeline).
- Regeneration (deterministic, ~40 s):
  ```
  python3 scripts/lane_gg.py --open-mode voronoi --w-against 0 --field-mode roadlane \
      --zoom 525,950,70,55 --zoom 425,590,75,75 --zoom 172,675,40,55 \
      --zoom 455,628,45,38 --zoom 60,820,50,60 --zoom-dpi 180 \
      --flow-out gg_viz/orz900d_lanes/orz900d_quality.flow --tag quality_vN
  ```
- Outputs in `gg_viz/orz900d_lanes/`: `stage2_dirs_zoom_*_z0..z4.png` (direction renders,
  yellow lines there are ROAD-SEGMENTATION boundaries, not flows!), GG dump
  `orz900d_lanes_quality_vN.txt`, and `orz900d_quality.flow` (editor round-trip).
- Editor: `scripts/gg_editor.html`, served from repo root
  (`python3 scripts/serve_viewer.py 8000 --directory .`):
  `http://localhost:8000/scripts/gg_editor.html?flow=/gg_viz/orz900d_lanes/orz900d_quality.flow&v=N`
  (`&v=` is a cache buster — bump it; `&cmode=0..3` opens in a specific color mode).
- Manual edits are LAW: `--flow-in edited.flow` rebuilds the GG with auto-fixes off,
  validation report-only.

## Editor controls
WASD/arrows pan, wheel zoom, R reset, 1/2/3/4/0 paint tools (E/S/W/N/neutral),
LMB paint, Shift+LMB rectangle, Alt+LMB picker, Ctrl+Z undo, Ctrl+S download .flow.
Status bar shows hovered cell as (row,col).
- **B** — flow boundaries: off -> opposing seams (yellow) -> all (thin white between
  perpendicular flows).
- **F** — color modes: 0 directions (4 colors) | 1 streams (each 4-connected
  same-direction component gets its own shade; adjacent components always contrast) |
  2 two-flow (blue {S,W} family vs orange {N,E} family — the two global circulation
  systems of right-hand traffic) | 3 wall-adjacent audit (cells touching a wall are
  colored by direction, everything else dark grey — direct visual check of the
  wall-following invariant).

## Design language (hard rules)
1. Cardinal only: every free cell directed; no neutral inside roads (grey = 0).
2. Each road = two monolithic lanes split by a smoothed section-half seam, right-hand
   rule: vertical road -> west half S, east half N; horizontal -> north W, south E.
3. Hard gates, all must be exactly 0: `head_on` (cell points into opposing flow),
   `wall_feed` (points into wall), `rogue` (perpendicular wedge mid-lane).
4. `stream_dump` = 0: run of >=3 adjacent cells dumping perpendicularly into the same
   line of another lane ("one stream pours into another") is forbidden; merges must be
   staggered as 45-degree stairs, at most 2 adjacent merge cells.
5. `vortex` = 0: no 2x2 rotational cycles (traps).
6. Seam steps: single diverter cells turning toward their OWN wall; never S/N head-to-head.
7. Pockets/notches feed INTO the adjacent road (on-ramps); bands along a road extend the
   lane direction with single drains at closed ends.
8. Dead ends: U-turn into the other lane of the same road. A one-cell U-turn is ONLY
   legal at a true dead end — if the straight continuation is legal, the flow continues
   (unjustified U-turns get straightened).
9. Junctions: the through axis sweeps the node with continuous rows; the terminating
   road merges via 45-degree wedges (deepest column at its own wall, turn-immediately at
   the seam); outer connections (e.g. E lane -> N lane around an elbow) follow the wall
   as a >^ staircase. Soft counters `cross_dump`/`left_feed` stay (intentional
   diverters/merges), currently ~1.3k/~4.7k.

## Generator pipeline (build_roadlane_field pass order)
1. Road segmentation (`road_segments`) + slit absorption: node cells sandwiched (<=2)
   between cells of the same road label get absorbed (kills pillar-shadow splits).
2. Seam-smoothed base paint (`road_seam_halves`): per-road section midpoint smoothed
   with slope limit <=1/row -> long straight seams; halves painted by right-hand rule.
3. Width-1 corridors: whole path components oriented to a single exit portal.
4. Pocket bands along roads, then pocket fill (chains toward the road).
5. Diverter pass on live state: seam-step head-ons -> turn to own wall; wall bumps ->
   detour within own lane; true dead ends -> U-turn.
6. Through-node fill in phases: dominant axis first (horizontal if horizontal roads
   touch the node on both E and W sides; else vertical-through; else larger contact),
   candidates first-legal (straight -> merge-into-road -> right -> left; NO neighbor
   scoring — scoring lets wedges infect the sweep). Terminating roads get
   `paint_merge_tapers` 45-degree wedges (depth = |line - seam|).
7. Cleanup engine to joint fixed point (12 rounds): clear violators ->
   `straighten_unjustified_uturns` -> `erode_sourceless_stubs` (sourceless
   perpendicular debris inside bands repainted to base lane direction) ->
   `unchoke_sinks`/`drain_search` -> `repair_sweep` -> `break_vortices` ->
   `dissolve_stream_dumps` (+locked escalation) -> `fill_sweep`.
8. `connect_dying_threads`: wall-following continuation for flows that die into a
   perpendicular lane (see lessons), then final polish rounds.

## Key algorithms / hard-won lessons
- `hard_legal(cell, dir)` is the single legality gate used by every pass: no wall_feed,
  no head-on (both directions), no incoming-reverse, no rogue, and
  `completes_stream_run` — a candidate that would complete a >=3 merge run is ILLEGAL
  for all passes. Putting stream-run awareness INSIDE hard_legal killed the
  fill<->dissolve oscillation at the source (dissolve work dropped 8239 -> 2660).
- Wall-follow connector (`wall_follow_connect`): classic right-hand wall following
  (wall must be on the right at start; two consecutive convex turns = abort), walks
  THROUGH any cells ignoring labels (corner cells are a label mishmash — labels killed
  earlier attempts), joins ONLY a cell flowing exactly in the thread's original
  heading; path is validated and painted in REVERSE (join -> head) with hard_legal and
  full rollback. Run it LATE (threads are created by diverters/unchoke, not base) and
  only from real dying threads (chain >=2 or fed cells) — running it from all 1391 lane
  tips created interlocking spirals and vortices.
- `drain_search(roots, strict)`: shared basin-drain for stuck cells AND 2x2 vortices —
  BFS backward over feeders, find a feeder with a legal alternative whose target lies
  OUTSIDE the whole inflow tree (strict), then reverse the chain. Draining back into
  the basin just rotates the trap — that was the vortex whack-a-mole.
- `locked` mask protects wall-follow threads from dissolve/repair; final passes may
  escalate with allow_locked (unlocking what they repaint) — otherwise threads cause
  permanent greys nearby.
- Render pitfall: stage2 PNGs draw yellow ROAD boundaries over cells; twice I misread
  them as flow breaks. The editor (arrows + B seams) is the source of truth for review.

## Current status (tag quality_v16)
head_on 0, wall_feed 0, rogue 0, stream_dump 0, vortex 0, grey 0 across all 96603 free
cells; 313 unjustified U-turns straightened (reference defect: cell (585,946) — a
northbound column U-turned into the southbound lane instead of merging into the E band),
89 sourceless stubs eroded. Soft: cross_dump ~1272, left_feed ~4734 (intentional
diverters/merges). Directed graph strongly connected after `--w-against 0` repair pass.

## Open items
- Residual 2x2 "v|^ bridges" between parallel same-direction rows (e.g. rows 572-573,
  cols 946-947): legal micro-lanes but visual noise; erosion widening (lateral-direction
  candidates for sourceless cells) is drafted but NOT applied yet.
- Junction semantics under user review via cmode=3 (wall audit) and cmode=2 (two-flow);
  the two-flow split exposed that some junction connections still read wrong to the
  user — expect more point fixes by (row,col).
- The field has never been benchmarked (no run_remote in this workstream); quality is
  structural/visual only.

# Tunable mechanisms — inventory (2026-06-21)

> **Source of truth is now `config/maps/*.json`, not code.** Per-map levers are no
> longer baked in `MAPFPlanner::initialize` / `MyScheduler::initialize`; the binary
> loads `config/maps/<map>.json` (over `default.json`) at startup via
> `my_planner/lever_config`. This file is the human-readable inventory; the JSON files
> are the machine-readable, per-run-recorded truth. `./bin/rr config-check` asserts the
> two stay in sync. (The geo/tfog always-default knobs still read compiled defaults
> equal to `default.json` — a pending follow-up to route them through the loader too.)

Every behavioral lever, its default, whether it's **baked ON**, and **on which maps**.
"Baked" = the value set in that map's `config/maps/<map>.json` overlay (eval can't set
env). Every knob's env var still overrides for farm A/B.
Debug/logging knobs excluded (LORR_*_LOG, _PROF, _DUMP, SRAND, FW_LOG).

Map buckets (`classify`): **DENSE/SPARSE_SMALL** ≤5000 cells (maze 32², room 64², rand 64²),
**MEDIUM** ≤200k (fulfill 140×500, bos 256²), **HUGE** >200k (orz ~200k–2M, iron ≥2M).
Planner per bucket: **iron(≥2M)→GeoPIBT**; everything else→**TFOG** fork.

Legend: ✅ baked ON (which maps) · ⬜ OFF by default (available lever) · 🔁 env-only knob.

---

## A. Planner choice — `src/MAPFPlanner.cpp`
| knob | default | state | maps |
|---|---|---|---|
| LORR_GEOPIBT | 1 | ✅ | iron only (area≥2M) → our GeoPIBT; else TFOG |
| LORR_TFOG | 1 | ✅ | all non-iron maps → TFOG fork |

## B. GeoPIBT executor — `my_planner/geo_pibt.cpp` (IRON ONLY)
| knob | default | state | note |
|---|---|---|---|
| LORR_GEO_ROTW | 4 | ✅ iron | rotation priced at true cost — **the iron win (+30%)** |
| LORR_GEO_INERTIA | 2 | ✅ iron | straight-continuation bonus (kills staircasing) |
| LORR_GEO_DIRW | 8 | ✅ iron | soft wrong-way lane penalty |
| LORR_GEO_LANEWMAX | 4 | ✅ iron | max width for lane steering |
| LORR_GEO_PATCH* | auto on 1912×1800 | ✅ iron | clot repulsion at the iron chokepoint (RC1040/CC1600/R110) |
| LORR_GEO_CONGW | 0 | ⬜ | congestion potential field OFF (CONGDIFF/DECAY/DEN/MIN tuned but inert) |
| LORR_GEO_LANEGATE | 0 | ⬜ | hard head-on wall (width≤2) |
| LORR_GEO_ONEWAY(_W/_R) | 0 | ⬜ | iron breach one-way (REFUTED — disconnects map) |
| LORR_GEO_BTW(_N/_DEN) | 0 | ⬜ | static demand-betweenness guidance |
| LORR_GEO_PRIOCAP | 0 | ⬜ | priority-ceiling (costs 5-8%, keep off) |
| LORR_GEO_ANTIOSC | 0 | ⬜ | anti-oscillation (costs 5-8%, keep off) |

## C. TFOG guide search — `my_planner/tfog_search.cpp` (all non-iron)
| knob | default | state | maps |
|---|---|---|---|
| LORR_TFOG_OPW | 1 | ✅→**6** | contraflow weight; **=6 on fulfill (140×500, ≥7500 agents)** |
| LORR_TFOG_VFW | 1 | ✅ all | total vertex-occupancy weight |
| LORR_TFOG_DENSW | 0 | ⬜→**4** | jam-detour field; **=4 on fulfill (≥7500)** only |
| LORR_TFOG_DENSSTUCK | 0 | ⬜→**1** | count only stuck agents into field; **ON on fulfill (≥7500)** = the "blocked-as-walls" idea, fulfill only |
| LORR_TFOG_TURNW | 0 | ⬜ | turn cost in guide g — **REFUTED at eval (project_turncost_refuted)** |
| LORR_TFOG_ROOMCAP | 0 | ⬜ | hard per-tile occupancy cap (close-the-doors) |
| LORR_TFOG_LANES | 0 | ⬜ | one-way vertical aisles (warehouse) |
| LORR_TFOG_DENST/DENSTHR | 16/8 | ✅ | density-field tile size / threshold (only matter when DENSW>0) |

## D. TFOG parallel Frank-Wolfe — `my_planner/tfog_flow.cpp`
Runs only at fleet ≥ PARMIN ⇒ **orz/fulfill/bos parallel; rand/room/maze sequential**. iron=GeoPIBT (N/A).
| knob | default | state | maps |
|---|---|---|---|
| LORR_TFOG_THREADS | hw−2 (≈30 eval) | ✅ | all parallel maps |
| LORR_TFOG_PARMIN | 1800 | ✅ | gate; orz/fulfill/bos parallel |
| LORR_TFOG_BMAX | nthreads×8 | ✅→**64** | batch size; **capped 64 on orz** (eval over-batch fix) |
| LORR_TFOG_KEEPOTHERS | 0 | ⬜ | remove-self-only flow — **REFUTED globally (batch-coord orz −25%); under sweep** |
| LORR_TFOG_SPREAD | 0 | ⬜ | spatial batch dispersion — **~inert (keys on start cell, not path overlap)** |

## E. Scheduler — `my_planner/my_scheduler.cpp`
| knob | default | state | maps |
|---|---|---|---|
| LORR_TAU_K | 3 | ✅ all | assignment slack multiplier |
| LORR_STARVE_W | 20 | ✅ all | starvation-override rounds |
| LORR_ACTIVE_CAP | 0 | ✅ baked per map | **orz** max(1200,0.3N) combined / max(1600,0.4N) sched; **room** 0.55; **rand/maze** 0.75; **fulfill** 0.104·trav (DISABLED on medcapoff main) |
| LORR_REMATCH | unset | ✅ orz | soft rematch budget 200k — **orz only** (flat on iron/fulfill) |
| **stuck-closure** (NARROW_SRC=4, HARD=1, CLOSE=6, PEN=1, T=5, STUCKS=2) | off | ✅ **orz** | `set_orz_closure_defaults()` — **this IS Q10's scheduler form**: stuck agents close narrow nodes, blocked-route tasks left unassigned (→pushable). orz-gated (−68% on warehouse if global) |
| **room semaphore stack** (zone roles + bridge/room-5 gates + corner cap + park 0.55) | off | ✅ **room** | `enable_room_defaults()` — room-64 only |
| LORR_NARROW_* (PEN/CAP/T/CAPK/SRC/P/HARD/CLOSE) | off | ⬜ except orz | the closure machinery; only orz bakes it on |
| LORR_DENS_PCT | 40 | ⬜ | density-diversion (src=5) — iron-class open maps, not baked |
| LORR_ROOM_WIP / ROOM_CAP / ROOM_TILE | 0/12/16 | ⬜ | per-room WIP penalty (off; CAP/TILE inert until WIP>0) |
| LORR_ZONE_G / ZONE_XCAP | 0 | ⬜ | graph-zoning roles + X-park (room; folded into enable_room_defaults / sched-track) |
| LORR_SEM / SEM_RADIUS / SEM_TICK | off/1/0 | ⬜ | region occupancy semaphores (room; part of room defaults) |
| LORR_XSEM_N | 0 | ⬜ | A↔B bridge crossing ticket cap (room) |
| LORR_ROOMSEM* | off | ⬜ | older per-room goal-cap (superseded by SEM) |
| LORR_SCHED_POCKET | 0 | ⬜ | iron east-pocket specialist reservation % |
| LORR_SCHED_GETH | unset | ⬜ | force get_h ranking (disable oracle) — diagnostic |

## F. MAPFPlanner per-map bakes — `src/MAPFPlanner.cpp`
| knob | default | state | maps |
|---|---|---|---|
| LORR_ORZ_BMAX | 64 | ✅ orz | batch cap (see D) |
| LORR_FULFILL_OPW | 6 | ✅ fulfill≥7500 | (see C) |
| LORR_FULFILL_DENSW | 4 | ✅ fulfill≥7500 | (see C) |
| LORR_DRIFT | 1 | ✅ all | route starving unassigned agents to nearest pooled task |
| LORR_SUP_STREAK/BUDGET | 2/1024 | ✅ HUGE | wait-locked supplement A* (huge maps) |
| LORR_WARM_PCT | 30 | ✅ dense-small | warm-up ensemble budget share |
| LORR_PARK_MEDIUM | 0 | ⬜ | relocate parked medium agents (REFUTED −35%) |
| LORR_STATIONS | 0 | ⬜ | preprocess parking stations (drift target) |
| LORR_CORRIDOR_PEN | 0 | ⬜ | supplement A* narrow-cell penalty |
| LORR_ORACLE_MEDIUM | 0 | ⬜ | force oracle on plain medium |
| LORR_ORZ_RESCUE | 0 | ⬜ | GeoPIBT rescue on sealed freeze |
| LORR_CLIFF_GUARD | 0 | ⬜ | livelock priority-reset window |
| LORR_DELAY_FREEZE | 0 | ⬜ | delayed agents don't accrue wait-streak (orz: ON costs 12%) |

---

## Summary
- **~50 behavioral mechanisms.** Baked ON: GeoPIBT stack (iron), TFOG OPW/VFW (all) + OPW6/DENSW/DENSSTUCK (fulfill), parallel-FW + orz bmax cap, scheduler tau/starve/drift (all), active-cap (orz/room/rand/maze), rematch + **stuck-closure (orz)**, **room semaphore stack (room)**.
- **Per-map "specialist" levers that ARE on:** iron=GeoPIBT(rotw/inertia/dirw/patch); fulfill=OPW6+DENSSTUCK jam-detour; orz=cap+rematch+stuck-closure+bmax64; room=semaphore stack+0.55 cap; rand/maze=0.75 cap.
- **Biggest OFF / unexplored levers (the focus list):** GeoPIBT CONGW field (iron), TFOG ROOMCAP/LANES, per-room WIP cap, SCHED_POCKET (iron), DENS_PCT diversion, and the parking-placement ideas (Q11/Q12) which have **no mechanism yet**.
- **Already-built ≈ user ideas:** Q10 "don't assign blocked-route / stuck-as-walls" = `set_orz_closure_defaults` (orz, both tracks) + fulfill DENSSTUCK. The NEW Q10 work = generalize beyond orz/narrow + the planner target-release. Q11/Q12 (parking placement) are genuinely unbuilt.

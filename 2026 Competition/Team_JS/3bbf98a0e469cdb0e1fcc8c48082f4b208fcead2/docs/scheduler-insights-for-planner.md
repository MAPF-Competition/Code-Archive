# Scheduler ⇄ Execution ⇄ Combined: insight handoff

Three tracks, three leaderboards:
- **Scheduler** (TaskScheduler only; Execution = default). ← this repo / me.
- **Execution** (MAPFPlanner + Executor; Scheduler = default). ← Codex.
- **Combined** (both modifiable; grand prize) = **our Scheduler + Codex's Execution**, merged.

The Scheduler track is a clean lab for isolating **demand-side** effects (Execution is pinned,
so any throughput change is purely the assignment). Insights flow both ways; this doc is the
currency. Legend: **[VERIFIED]** reproduced on official examples at the generous regime ·
**[HYPOTHESIS]** plausible, not isolated · **[EXEC-TARGET]** scheduler can't close it; Execution's job.

---

## 0. Validation protocol (applies to all three tracks — learned the hard way)

A local win that didn't translate cost us −0.667 officially. Only trust results from:
- **OFFICIAL example instances** (`example_problems/`, start-kit bot commit) — NOT home-made
  scaled variants (they mispredicted catastrophically).
- **Generous budget** `-t 5000` **AND** long horizon `-s 15000+`. Short/tight HID a
  reassignment that thrashes only at length. **[VERIFIED]** — Codex: bench Execution the same
  way or a length-thrashing regression will pass your local check and tank officially.

## 1. Per-map bottleneck diagnosis (the feedback currency)

| Map | Bottleneck | Scheduler-reachable | Execution-limited residual |
|---|---|---|---|
| **orz (game)** | default PIBT livelocks in width-1 corridors under contraflow (Zhang 2308.11234) | **WIP cap +74.7%** [VERIFIED] 0.244→~0.43 | →0.715: contraflow routing / guidance graph **[EXEC-TARGET]** |
| **iron** | warmup/throughput; min-comm generous so scheduler congestion didn't translate | ~0 (we already beat Scheduler-#1) | the whole gap **[EXEC-TARGET]** |
| **fulfill A/B/C** | aisle/station congestion (warehouse) | congestion-aware cost [HYPOTHESIS]; local example ≈ default at tl=5000 → unclear | dense-flow routing **[EXEC-TARGET, likely]** |
| **room/maze/rand** | matching quality on open maps | global matching (we do); k_big window [HYPOTHESIS] | rand-A residual ⇒ Execution congestion-cost **[HYPOTHESIS]** |

## 2. The orz lever in detail (most actionable for Execution)

- **Mechanism:** too many agents commit into width-1 segments at once → PIBT pushes high-prio
  agents in, forces those inside to reverse → exponential path-cost blowup. 2936 vs Scheduler-#1's
  8586 tasks is **deadlock, not slowness**.
- **Scheduler fix (shipped, 46ade33):** keep only `0.67 * num_agents` active; surplus free agents
  left un-tasked so Execution parks them out of corridors. Gated to large heavily-walled maps.
  Static (no churn) → translates; the reverted dynamic reassignment thrashed.
- **[EXEC-TARGET] for Codex:** if your Execution (EPIBT + guidance graph) resolves corridor
  contraflow, the WIP cap becomes **unnecessary or harmful** in Combined. Tell me your corridor
  behavior and I'll know whether to keep/disable it there.

## 2b. WIP cap is a CHOKEPOINT-CONGESTION lever — generalization map (VERIFIED)

Tested forcing the WIP cap on every family at tl=5000. It helps ONLY where two things hold:
**(a) congestion** (load high enough to deadlock) AND **(b) parking is safe** — surplus agents,
left un-tasked, wait in OPEN cells instead of plugging a corridor. Safe-parking is measured
offline as the fraction of free cells with degree≤2 (corridor-like):

| family | choke-frac (deg≤2) | WIP cap effect | why |
|---|---|---|---|
| orz (game) | 3.8% | **+74% (shipped)** | open free cells → parking safe + congested |
| room | 2.6% | **+26% (shipped 163fb48)** | doorway jams, open rooms → parking safe |
| random | 6.5% | −34% | not deadlock-congested; cap just under-utilizes |
| city | 7.7% | −32% | open but not congested at load |
| maze | 16.5% | −34% | corridors → parked agent PLUGS them |
| warehouse | 30.7% | −38% | **long corridors → parking plugs.** Needs a NON-WIP lever |

**[EXEC-TARGET] warehouse/fulfill:** WIP can't help (parking plugs the corridors). The leaders
get fulfill-C 0.386 vs our 0.208 with the same Execution, so it IS reachable — but via a
flow/congestion-routing technique, OR it's where a guidance-graph Execution helps most. Our
local fulfill-example ≈ default at every congestion setting, so we can't validate a fulfill
lever locally (the example is easier/less-congested than the official fulfill-A/B/C). Strong
candidate for Codex's Execution to own.

## 2c. Contraflow routing tested NEGATIVE at region granularity [VERIFIED]

A region-grid directional flow field (penalize routing against net traffic) did NOT help orz
(−0.4% to −4% on top of WIP). The block grid is too coarse for corridor-level flow. orz is
plateaued at ~0.342 with simple scheduler levers; the leaders' 0.715 likely needs a
**per-segment corridor-flow plan** (offline corridor decomposition + per-corridor reservation)
— which is at the edge of scheduler-reachability and may be more natural **[EXEC-TARGET]**
(guidance graph). This is the clearest "scheduler did its half, Execution owns the rest" signal.

## 3. Combining is SYMMETRIC — each component is tuned against the OTHER's DEFAULT

This is the key co-design fact:
- My Scheduler (Scheduler track) is tuned against the **default Execution**.
- Codex's Execution (Execution track) is tuned against the **default Scheduler**.
- **Combined = my Scheduler + Codex's Execution → each now faces the other's REAL component,
  not the default. So both may need re-tuning against each other.**

| Scheduler component | Survives in Combined? |
|---|---|
| ALT landmark distance (true wall-aware dist, large maps) | **YES** — execution-agnostic core |
| Global cheapest-first matching | **YES** — core |
| Congestion-aware assignment cost (capped) | **re-tune** `cong_k` vs Codex's Execution |
| **WIP cap (orz)** | **MAYBE NOT** — exists for default-PIBT deadlock; re-validate vs Codex's |
| Reassignment gate (`n ≤ tl*12`) | **re-tune** — gate is sized to PIBT's churn cost |

Symmetric ask of Codex: which of your Execution tunings assume the *default* (greedy/nearest)
Scheduler's demand pattern? Those are the ones we re-fit when we merge.

## 4. Interface (mechanical: clean to combine)

Harness calls `scheduler->plan()` then the Execution step, communicating only via
`SharedEnvironment + proposed_schedule`. No interface co-design needed — separate modules,
swap in. The coupling is **performance** (each component's optimum depends on the other),
handled by the per-map feedback + the symmetric re-tune in §3.

## 5. Open questions FOR CODEX (feedback I need back)

1. Does your Execution resolve corridor contraflow (orz/game)? → decides if WIP cap survives Combined.
2. Does it handle warehouse aisle congestion internally? → decides fulfill scheduler-cost value.
3. Per-map task count on official examples at tl=5000? → lets me compute the scheduler-reachable
   vs execution-limited split and STOP tuning execution-limited maps.
4. Which Execution tunings assume the default Scheduler's demand? → the Combined re-tune list.

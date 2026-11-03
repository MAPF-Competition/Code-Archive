# Eval run config — how it works, what's randomized, and how to research a map

This is the **reference + methodology** for understanding how a LoRR 2026 eval instance is
configured and randomized, and how to deep-research one map's config space. The ROOM map
was done first (this is the worked example, full detail in
[`room_config_research.md`](room_config_research.md)). Use this to do the same for
**iron, orz, fulfill-A/B/C, bos, rand-A, maze-A/B**.

---

## 1. How a run is configured

A run = a **map** + an **agent set** + a **task stream** + **runtime delays**, driven by a
`problem.json` (see `example_problems/<domain>/*.json`). Example (`room.domain/room_200.json`):

```json
{
  "mapFile":  "maps/room-64-64-16.map",        // the grid (. = free, @/T = obstacle)
  "agentFile":"agents/room-example_250.agents", // start cells (line1=comment, line2=N, then N cell indices)
  "teamSize": 200,                              // agents ACTIVATED (first teamSize of the .agents file)
  "taskFile": "tasks/room-example_250.tasks",   // task stream (each task = comma-sep errand-cell list)
  "numTasksReveal": 1.5,                         // task-reveal multiplier (see §3)
  "agentCounter": 3,                             // max_counter: ticks per FW/rotate action (the "speed")
  "agentSize": 1.0,
  "delayConfig": { "seed":0, "minDelay":10,"maxDelay":30, "eventModel":"poisson",
                   "pDelay":0.01, "durationModel":"uniform", "gaussMeanRatio":0.5,"gaussStdRatio":0.22 }
}
```
Two values are **CLI**, not in the json: `--simulationTime` (makespan, # ticks) and
`--planCommTimeLimit`/`-t` (per-step planner+scheduler wall budget, ms). `rr` sets these
from `rr/instances.toml` (`ticks`, and the eval comm default).

### `.tasks` / `.agents` file format
```
# version for LoRR 2026
1375              <- count
3457,382          <- task 0 = errand cells [3457, 382]  (pickup -> dropoff -> ...)
...               <- a task with 4 errands has 4 comma-separated cell indices
```
`.agents` is the same shape but one start-cell index per line. Both are **pre-generated
offline** (uniform-random over reachable cells, with a generator seed) and are **FIXED** for
the instance — they are *not* re-randomized at runtime.

---

## 2. What is FROZEN vs RANDOMIZED

An eval instance = **ONE fixed point** in the parameter space below **+ a delay seed**.
- **Frozen for the instance** (baked into the files/scalars): the map, the `.agents` start
  set, the `.tasks` errand stream (locations + #errands/task), `teamSize`, `agentCounter`,
  `numTasksReveal`, `--simulationTime`, `-t`. Same every run.
- **Randomized at RUNTIME**: only the **delays** — `DelayGenerator(seed)` fires STOP events
  per agent per tick (`eventModel` bernoulli/poisson at rate `pDelay`), each freezing the
  agent for `minDelay..maxDelay` ticks (`durationModel` uniform/gauss). This is the main
  source of the **±13% per-instance run-to-run jitter**.
- **Offline-randomized** (fixed once, but drawn from a distribution when the file was made):
  agent starts and task errand cells — sampled **uniform-random from reachable cells** (no
  distance weighting). #errands/task and the trip lengths they imply are a property of how
  that map's `.tasks` was generated — **this is the main thing to reverse-engineer per map**.

### Parameter axes + official ranges (the "from what values")
| param | official range | where | notes |
|---|---|---|---|
| team size | 50 – 10,000 | `teamSize` | density driver |
| max counter | 3 – 10 | `agentCounter` | ticks/action; higher = slower agents |
| #errands / task | 2 – 5 | `.tasks` row length | longer tours, longer service |
| task placement | uniform / dist-weighted | task-gen | LoRR 2026 = uniform-random reachable |
| numTasksReveal | ~1.0 – 3.0 | `numTasksReveal` | more = more concurrent options, less idle |
| delay prob `pDelay` | 0.0005 – 0.02 | `delayConfig.pDelay` | per-agent per-tick event rate |
| delay magnitude | 1 – 200 | `min/maxDelay` | **dominant difficulty axis** (long delays freeze agents) |
| delay event model | bernoulli / poisson | `eventModel` | ~neutral |
| delay duration model | uniform / gauss | `durationModel` | ~neutral |
| sim length | 3,000 – 60,000 | `--simulationTime` | tail maps (orz) collapse late |
| comm time `-t` | 250 – 5,000 ms | `--planCommTimeLimit` | planner+sched budget/step |

Scoring: **11 discrete instances**, per-instance = `our_tasks / best_known_tasks` (best across
all teams), total = Σ. room-A and room-B are *separate* line items, not an average. See
[`project_official_scoring_single_sub`] in memory.

---

## 3. `numTasksReveal` (subtle, matters)
The simulator keeps a *revealed* task pool; an agent is only assignable a task once revealed.
`numTasksReveal` scales how many are visible relative to the fleet. Low reveal (→1.0)
starves the scheduler (idle agents, no options); high reveal (→3.0) gives the matcher more
choice and lifts throughput. It is an **instance property, not our knob** — but our score is
sensitive to it (room: reveal 1.0→3.0 gave 409→743 farm tasks). When researching a map,
note where its reveal sits and how sensitive we are.

---

## 4. Worked example — ROOM (full detail in `room_config_research.md`)
What the deep research established for room (the template depth):
- **room-A vs room-B are the SAME map**, differing in **task length**: room-A ≈ 3× shorter
  trips than room-B (room-A avg trip ~26 cells; reconstructed from `actualPaths`). They want
  *opposite* levers (short→door-semaphore, long→parking). See `project_eval_instance_task_lengths`.
- Our proxy was calibrated at the **LOW corner** (counter=3, errands=2, comm=1000) → maximal
  headroom to be fragile *above* it.
- **Per-axis sensitivity sweep** (mevspace, OMP=1, `scratchpad/room_research.py`): counter,
  pDelay, errands, delay-magnitude are **graceful "hard"** (Q2); the only *catastrophe* found
  was a **Hungarian-build timeout bug** at errands≥4 / reveal=2.0 / comm≤500 (→ 0 throughput),
  fixed Pareto-safely (`rrb_09b30cc6c475`) — but it does NOT bite eval's room/maze configs.
- **Verdict**: room is mid-pack on eval (ratios ~0.73/0.78), not a problem child; its ~25%
  headroom is structural (interior PIBT congestion), not a config knob.

---

## 5. METHODOLOGY — how to research ANY map's config (for other Claudes)
Goal per map: (Q1) are we silently fragile on the *actual* eval config (overfit/clots), and
(Q2) where is genuine difficulty — and reverse-engineer where the eval instance sits in §2.

1. **Read the proxy** `rr/instances.toml` entry + its `problem.json` + `coherence_note`.
   Note teamSize, agentCounter, numTasksReveal, delayConfig, ticks, and the calibrated
   farm-vs-eval ratio. Identify which axes are at the low/high corner.
2. **Reconstruct the eval task profile** from a finalized eval run's `actualPaths`
   (`utils/snapshot_positions.py` / dead-reckon; see `project_actualpaths_reconstruction`):
   avg trip distance (pickup→dropoff), #errands/task, reveal behavior. THIS tells you the
   real config point, which the public proxy may not match (room-A real trip ~26 vs the
   short proxies' ~16).
3. **Per-axis sweep on the farm**, eval-faithfully: vary ONE axis at a time via env/CLI over
   its official range (§2), hold the rest at the eval point. Use the right thread count for
   the map's planner (sequential FW maps: OMP=1 is eval-faithful; iron/orz GeoPIBT are
   **thread-sensitive** — farm at ≤16 cores under-reads eval's ~30; don't trust absolute
   iron/orz numbers, only directions). **Respect the share policy: ≤4 cores/sim on shared
   boxes (NEVER 30 on polimi-gpu).**
4. **Classify each axis**: smooth decline = genuine difficulty (Q2, not our fault); a *cliff*
   to ~0 or a runaway `blocked_wait%` = overfit/clot/bug (Q1, fixable). `analyze_run.py --json`
   gives `blocked_wait%` as the clot signal.
5. **Anchor to reality**: pull the real per-instance eval ratios (`utils/lorr_api.py board`)
   so you don't over-claim — farm numbers are pessimistic (esp. iron/orz/fulfill) and
   calibrated proxies sit ~0.9× eval at 8 threads.
6. **Write it up** as `<map>_config_research.md` and add a one-liner to memory.

### Per-map starting hypotheses (from current knowledge)
- **iron** (10k/60k, GeoPIBT): thread-sensitive (eval 30thr ≈54k, farm ≪); smooth decay, no
  cliff; levers are rotation/inertia, not config. One-way breach (`LORR_GEO_ONEWAY`) is
  default-OFF and *disconnects* the map — verify before touching.
- **orz** (4k/40k): late collapse ~t4-8k; oversaturated (cap ~0.4N); farm timing is
  thread-sensitive and *overscores* at some thread counts — never trust orz farm deltas.
- **fulfill-A/B/C** (warehouse): congestion-bound (blocked_wait ~60%); A wants full fleet,
  B wants the cap; A vs C differ by **#errands/task** — exactly the §2 axis to reconstruct.
- **bos**: open + delay-dominated (forced_delay ~28%); difficulty is the delay axis.
- **rand-A / maze**: near ceiling; calibrated proxies land ~0.9× eval at OMP=8.

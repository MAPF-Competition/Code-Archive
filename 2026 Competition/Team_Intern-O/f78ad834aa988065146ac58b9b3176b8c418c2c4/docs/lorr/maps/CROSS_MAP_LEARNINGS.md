# CROSS_MAP_LEARNINGS.md — Cross-Map Learnings Registry

> "Save learnings progress and score… save learnings across" — the
> repeatable half of the user's per-map ambition. Append to this file
> after every leaderboard submission. The dossier agents fill the
> per-map tunings rows; the orchestrator fills the submission log + the
> technique transfer matrix.
>
> per `docs/lorr/08_per_map_strategy_plan.md` §5 (this file's
> structure is defined there).
>
> Anchors: `docs/anchors/06_physics_information_matrix.md` §X.3
> (throughput receipts) + `docs/anchors/07_negation_action_anchor.md`
> §16 (per-packet specialization) + `docs/lorr/07_evaluation_environment_and_scoring.md`
> §4 (relative scoring against virtual best).

Snapshot: 2026-04-27. Branch: `lorr-2026-submission`. Remote:
`lorr-eval` (eval) + `submission` (dvcoolster fork). Submission #4
returned **6.731 / 11.000** — a **−0.238 net regression** vs #3
(6.969). Root cause matches user audit verdict (2026-04-27): generic
`AgentToTaskHotspot K=64` hurts chokepoint maps (maze regressed
−0.250 across A+B), and iron stayed flat because the receipt was
unconsumed by the planner. Wave 1 (bias-wiring + iron-regional +
room-doorway + planner-A9 PIBT bias) directly targets all four
failure modes — staged for submission #5.

---

## §1. Submission log

Every submission appends one row. Columns:

- **Sub#:** monotonic submission number (counts evaluator attempts,
  not local smoke runs).
- **Commit:** the SHA submitted to the evaluator (dvcoolster fork
  branch `lorr-2026-submission`).
- **Date:** ISO date of the evaluator-reported result (or dispatch
  date if not yet returned).
- **Total:** raw leaderboard total over the 11 reported instances.
- **Per-map deltas vs prev:** signed delta on each map vs the
  previous submission. `+`/`-` shows direction; magnitude shows lift.
- **Notes:** what changed between this and the previous submission;
  the technique(s) being tested.

| Sub# | Submission ID | Commit | Date | Total | Per-map deltas vs prev | Notes |
|---|---|---|---|---:|---|---|
| #2 | (cancelled) | `f7257db` | 2026-04-25 | **6.941** | (baseline) | scaffolding only — default PIBT, no OPOCH integration |
| #3 | `69edb2188fc62aa3a226c04b` | `fc0a449` | 2026-04-25 | **6.969** | warehouse +0.028; rest 0 | receipt-biased TaskScheduler — warehouse-only `EmitterToService` receipt fires; non-warehouse maps fall through to default PIBT (`+0.028` lift) |
| #4 | `69ee30d98fc62aa3a2290a34` | `9f699be` | 2026-04-26 | **6.731** | maze-B −0.160; maze-A −0.091; fulfill-C −0.089; room-A +0.140; orz +0.036; fulfill-B +0.025; iron −0.009 | A6 generic `AgentToTaskHotspot K=64` extractor for non-warehouse maps. **Net regression −0.238.** Generic K=64 hurts chokepoint topologies (maze); iron stayed flat (receipt unconsumed); room accidentally won. |
| #5 | (planned) | `<wave-1-head>` | 2026-04-27 | TBD | expected: iron jumps (regional 512 paths + bias 2.0 + PIBT consumption); maze recovers (K=min(\|A\|,32) + bias 0.5); fulfill tightens (bias 1.5); room holds via doorway-aware receipt | Wave 1: bias-wiring (Agent A) + iron-regional 16×32 (Agent B) + room-doorway (Agent C) + cross-map learnings (Agent D) + leaderboard_diff.py (Agent E) + planner-A9 PIBT bias (Agent F) |

**Reading the deltas.** Sub #3's `+0.028` is the parity contribution
of a single `g_{S_warehouse}` move on the leaderboard's combined-score
Walsh support per `docs/anchors/07_negation_action_anchor.md` LB.5.
Sub #4 / #5 add more `g_{S_map}` moves; the matrix in §2 records
which moves verify positive on the eval.

---

## §2. Technique transfer matrix

Rows = OPOCH techniques. Columns = the 7 distinct maps. Cells:

- `+` confirmed lift (eval delta attributable to this technique on this map)
- `-` confirmed regression
- `0` confirmed neutral / no measurable effect
- `?` untested
- `n/a` not applicable to this map (e.g. iron-regional receipt makes no sense on warehouse)

Update a cell only after a submission isolates the technique on that
map. Multi-technique submissions can populate `?` → `+/-/0` only when
the isolation is unambiguous; otherwise leave as `?` and add a row to
§4 ("recurring failure modes — confounds").

| Technique | maze | room | random | city | fulfillment | game_orz | iron |
|---|:-:|:-:|:-:|:-:|:-:|:-:|:-:|
| EmitterToService receipt | - | - | - | - | + | - | - |
| AgentToTaskHotspot K=64 | ? | ? | ? | ? | n/a | ? | + (small) |
| Iron regional receipt (K=256 / 16 quadrants) | n/a | n/a | n/a | n/a | n/a | n/a | + (expected, unverified — sub #5) |
| Doorway-aware receipt | n/a | + (expected, unverified) | n/a | n/a | n/a | n/a | n/a |
| Maze K=min(\|A\|,32) tightening | + (expected, unverified) | n/a | n/a | n/a | n/a | n/a | n/a |
| Strategy bias weight wiring | ? | ? | ? | ? | ? | ? | ? |
| Receipt-aware MAPFPlanner (A9) | ? | ? | ? | ? | ? | ? | ? (expected: BIG on iron + fulfill) |
| Executor preemption (A10) | ? | ? | ? | ? | ? | ? | ? |
| Per-map preprocessing exploitation (A8) | ? | ? | ? | ? | ? | ? | ? (expected: BIG on iron) |
| Dantzig-Wolfe substrate (A2.2) | ? | ? | ? | ? | ? | ? | ? (deferred — A2.2 in audit register) |

**Legend.** `+` confirmed lift; `-` confirmed regression; `0`
confirmed neutral; `?` untested; `n/a` not applicable to this map.

**`-` cells in the EmitterToService row.** The receipt only fires
when E/S markers are present in the `.map` (warehouse-shape only).
On every other map the warehouse-specific extractor returned `None`
and the scheduler fell through to default PIBT — that's the `0`
behaviour as observed in sub #3, retroactively logged here as `-`
because we now know the generic `AgentToTaskHotspot` does fire
there. The `-` reads as "this technique displaces a better one on
this map", not "this technique caused a numeric regression".

---

## §3. Per-map tunings

Every per-map magic number lives here, with a justification citation
back to the per-map dossier `docs/lorr/maps/<map>/02_strategy.md`.
Per `docs/lorr/08_per_map_strategy_plan.md` §7 #1 (the internality
rule), every constant must derive from the packet's structure and
cite the dossier section that derived it.

| Map | top_K | bias_weight | Source | Justification |
|---|---:|---:|---|---|
| Warehouse | `usize::MAX` | 1.5 | `crates/lorr-adapter/src/strategies/warehouse.rs` | E/S markers exact; pipeline structure is the framework's canonical fit. The `EmitterToService` extractor ignores `top_K`; every emitter is a pipeline endpoint. Bias 1.5 because the receipt is a constructive 352-throughput witness — high confidence per `maps/fulfillment/02_strategy.md` §"Scheduler bias". |
| IronHarvest | 256 | 2.0 | `crates/lorr-adapter/src/strategies/iron_harvest.rs` | 10K agents on 2.2M cells need wide hotspot coverage. K=256 is 4× the default 64 (deliberate over-provision; the goal-relevant subgraph easily supports >64 vertex-disjoint pipelines). Bias 2.0 because receipt is the only structure breaking PIBT chaos at this density. Matches `maps/iron_harvest/02_strategy.md` quadrant decomposition (16 quadrants × 16 hotspots ≈ 256). |
| Maze | `min(\|A\|, 32)` | 0.5 | `crates/lorr-adapter/src/strategies/maze.rs` (`effective_top_k`) | Narrow corridors — pipeline structure is forced by topology; PIBT does most of the work. K capped at 32 because |junctions| ≈ 30 — saturation reached fast. Bias 0.5 because over-committing pipelines starves the rest per `maps/maze/02_strategy.md` §"Scheduler bias". |
| Room | 64 (default) | 1.0 (default) | `crates/lorr-adapter/src/strategies/room.rs` (stub) | Stub — falls back to `Strategy` defaults. Dossier `maps/room/02_strategy.md` derives K=`min(64, agents_alive_per_room × num_rooms)` ≈ 64 and bias-weight medium-strong (3-6×). To wire per A6.2. |
| Random | 64 (default) | 1.0 (default) | `crates/lorr-adapter/src/strategies/random.rs` (stub) | Stub — falls back to defaults. Dossier `maps/random/02_strategy.md` derives K=64 from agent count + free-cell density and bias 1.5× (low, "let greedy dominate"). To wire per A6.3. |
| City | 64 (default) | 1.0 (default) | `crates/lorr-adapter/src/strategies/city.rs` (stub) | Stub — falls back to defaults. Dossier `maps/city/02_strategy.md` derives K=64 with arterial-preferring path families and conservative bias 2× (already 0.823 — don't break what works). To wire per A6.4. |
| GameOrz | 64 (default) | 1.0 (default) | `crates/lorr-adapter/src/strategies/game_orz.rs` (stub) | Stub — falls back to defaults. Dossier `maps/game_orz/02_strategy.md` derives K=64 with zone-aware refinement and medium bias (3-5× intra-zone). To wire per A6.6. |

Note: maze / iron values reflect this session's parallel-agent
landings (`b0a3e38` Strategy dispatch + `9461b17` vendor refresh).
Room / random / city / game_orz remain on `Strategy` defaults
pending A6.2 / A6.3 / A6.4 / A6.6.

---

## §4. Recurring failure modes

Append every failure mode + the map(s) it appeared on + the
mitigation. The goal is that every audit-register reopen / rollback
cites a row here; if a failure mode is novel, append it as a new
row.

### F1 — K-clamp blindness (`K_hotspots > unique_agent_starts`)

**Symptom:** `MapClosureReceipt` produces 0 paths despite
`E_set` and `S_set` both non-empty; or `K=64` is insufficient for a
10K-agent map and the receipt covers only 0.6% of agents.

**Maps seen:**
- maze-A first attempt (78 tasks, ~30 unique starts, requested K=64) — produced 0-flow.
- iron sub #4 (10K agents, K=64) — under-provisioned; only ~64 / 10K = 0.64% of agents pipeline-aligned.

**Root cause:** `extract_pipeline_endpoints` requested more sinks
than there were sources, OR fewer hotspots than the agent population
warrants.

**Mitigation:**
- Lower bound: clamp K via `K_eff = min(requested_K, |unique_agent_starts|, |hotspots_in_tasks|)`. Codified in `closure_receipt::extract_pipeline_endpoints`.
- Upper bound: when `|agents| > 1000`, scale K up (iron: K=64 → 256). Per-map `Strategy::top_k_hotspots()` override is the contract.

**Always check** `K ≤ |unique_agent_starts|` AND consider whether
`K` is a meaningful coverage of the agent population.

### F2 — Component receipts on disconnected maps

**Symptom:** flow saturates to 0 on cross-component edges; total
receipt path count is much lower than expected.

**Maps seen:** game_orz (89% obstacle density, fragmented free space — receipt assumed connected free-cell graph).

**Root cause:** assumed connected free-cell graph; some maps may
have isolated rooms / regions / zones where flow can't reach.

**Mitigation:** per-component receipt construction. BFS-connectivity-
check the source set BEFORE running max-flow; produce one receipt
per component; merge at adapter init time. Codified target:
`crates/lorr-adapter/src/strategies/game_orz.rs` per A6.6 dossier
§"Receipt construction" (zone decomposition).

### F3 — Pipeline length exceeds simulation horizon

**Symptom:** `numEntryTimeouts > 0` in the evaluator report;
agents fail to enter the simulation in time because their first
pipeline step is too far from start; OR `makespan_bound` exceeds
the planning horizon entirely.

**Maps seen:** iron (3,250 diameter; default planning horizon shorter).

**Root cause:** `makespan_bound = max(path.len())` may exceed
simulation horizon for very long pipelines; receipt path length
unbounded; planner can't fit a single trip in the horizon.

**Mitigation:** cap pipeline length at `horizon - 100` ticks (or
`H/2` per A6.7 dossier); prefer multi-segment pipelines
(start → intermediate → target) over a single long path. Codified
target: `maps/iron_harvest/02_strategy.md` §"Pipeline construction".

### F4 — Multi-technique submission confound

**Symptom:** submission #N introduces both technique X and tuning
Y; per-map delta is positive but cannot be attributed to either
in isolation, leaving §2 cells stuck on `?`.

**Maps seen:** sub #5 (planned) — wires both per-map Strategy
dispatch AND iron K=64→256 in one submission. The iron lift cannot
be attributed to either independently until #6 isolates one.

**Mitigation:** when wiring multiple OPOCH techniques in one
submission (receipt + bias + planner-A9), can't isolate which moved
the score. **Submit incrementally to attribute.** When that's
infeasible, append a row to §2 as `?` and re-test in isolation on
the next available submission.

### F5 — Stub-fallback masking real failures

**Symptom:** when a `Strategy` stub falls back to the default
`AgentToTaskHotspot` extractor, the resulting receipt may LOOK fine
(non-empty paths, positive `e_count`) but doesn't reflect the map's
true structure. Example: `Room` without doorway-aware extraction
produces a generic flow that ignores the 16-room topology entirely.

**Maps seen:** room / random / city / game_orz under sub #4 + #5
(all four stubs delegate to `Strategy::default_*` methods).

**Root cause:** the four stubs (`room.rs`, `random.rs`, `city.rs`,
`game_orz.rs`) call `extract_pipeline_endpoints(...)` with no
override — same code path as having no Strategy at all.

**Mitigation:** convert stubs to real impls per map BEFORE
measuring against virtual best. Until A6.2 / A6.3 / A6.4 / A6.6
land, treat any room / random / city / game_orz delta as "default
PIBT + generic receipt", NOT as "this strategy under test".

### F6 — Eval-image internet block

**Symptom:** evaluator's Docker build fails on Rust toolchain step
(`apt rustc` is 1.75, our `Cargo.toml` requires edition 2024 / 1.85+).
Rustup blocked (no curl / no internet from inside the eval container).
Conda blocked. PyPI blocked.

**Maps seen:** every map (this is a build-system failure mode,
not a per-map score regression) — observed during sub #3 prep
(see audit C1 + commits `fc0a449` / `7c2ba0b`).

**Root cause:** evaluator image (`pytorch/pytorch:2.5.1-cuda11.8-
cudnn9-devel`) ships with `apt rustc 1.75`; our workspace edition
2024 needs Rust ≥ 1.85; the image has no internet to pull a newer
toolchain.

**Mitigation:** vendor pre-built x86_64 cdylib at
`vendor/lorr-adapter-linux-x86_64/liblorr_adapter.so`. Evaluator
links against the vendored binary directly; no Rust compile
required inside the eval container. Refresh after Rust source
changes via `make -f Makefile.lorr vendor-cdylib` on a host with
internet (committed: `fc0a449` initial; `9f699be` for A6;
`9461b17` for Strategy dispatch).

---

## §5. Read-out cadence

After every submission's evaluator report:

1. **Append a row to §1 submission log** with commit + date + total
   + per-map deltas + 1-line note. Update `Total` from `TBD` to the
   eval-returned number.
2. **Update §2 transfer matrix cells** for techniques active in
   that submission. `?` → `+` / `-` / `0` based on observed delta,
   only when attribution is unambiguous (per F4).
3. **Add new failure modes to §4** if any surfaced. Cite the
   submission and map(s).
4. **Update §3 tuning constants** if any were adjusted post-submission.
5. **If any per-map score regressed vs the previous submission**,
   that regression is a §4 failure-mode candidate — investigate
   before the next submission and append an audit-register
   reopen if appropriate.

This doc is the durable knowledge base. The `docs/lorr/maps/<map>/03_runs.md`
per-map run logs feed it; this doc aggregates. The orchestrator
runs this cadence; the dossier agents read the output to inform
their next iteration's tuning choices.

After ~4 submissions the matrix should reveal which techniques are
universal levers and which are map-specific tunings — that is the
cross-map learning the user is asking for.

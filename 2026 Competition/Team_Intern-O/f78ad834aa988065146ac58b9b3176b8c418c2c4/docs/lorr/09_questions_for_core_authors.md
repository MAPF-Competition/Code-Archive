# 09 — Questions for the Core Authors

> Open questions where theory↔implementation has a real gap, where the
> framework's prescription is ambiguous against a concrete LoRR
> engineering decision, or where a tuning constant lacks anchor backing.
>
> Per dvcoolster's invitation (2026-04-26), elaborated for relay to the
> framework's core authors. Each question states **Context** (what we
> built/tried that triggered it), **Ask** (the specific ambiguity),
> **Why it matters** (the implementation decision that blocks on the
> answer), and **Default if unanswered** (what we proceed with absent
> guidance).
>
> Status legend: 🔴 blocking submission progress; 🟠 high — affects
> next-session work; 🟡 medium; 🟢 future-session.

---

## Q1 — Receipt coverage on dense-agent maps (Iron) 🔴

### Context

Submission #3 (commit `fc0a449`) on `Main Combined` scored **6.969** —
matching virtual best within `~21%` on most maps but only **0.275** on
iron (`iron_harvest`, `1800×1912`, `10000` agents, `15358` tasks). The
framework's MAPF deliverable per `06_physics_information_matrix.md`
§X.3 + framework §4 is the closure receipt: vertex-disjoint E→S paths.

A6 (commit `bd1fb2a`) generalised receipt construction for non-E/S
maps: emitters = unique agent start cells, sinks = top-K most-frequent
first-errand task locations. With K=64 we got **64 disjoint pipelines**
through iron's 1912×1800 grid from 10000 unique agent starts. That
covers `64 / 10000 = 0.64%` of agents per tick. Strategy module A6.7
(in flight, parallel agent) widens to K=256.

### Ask

The framework states `MaxThroughput = |E|` per tick on warehouse
(verified with `|E|=352`). On iron the analog `|E|` would be the
number of distinct concurrent-pickup-capable cells.

1. **Is the framework's "MaxThroughput = |E|" claim a per-tick bound
   (only |E| pickups can occur at any single tick) or a steady-state
   bound (the entire path family handles |E| simultaneous flows over
   their length)?** Our reading was the latter; the per-tick reading
   would mean iron's pipelines support 64 concurrent pickup events
   per tick, but with 10K agents only 64 are "in pickup posture" at
   any tick — a structural constraint, not a throughput cap.
2. **For 10000 agents on iron, does the framework prescribe
   |paths| = 10000 (one per agent) or |paths| = |task hotspots|
   (one per sink)?** The current Edmonds-Karp on a vertex-split graph
   computes max-flow = `min(|emitters|, |sinks|)` which clamps to K.
   The "true" framework receipt for 10K agents might be **multi-commodity
   flow** with K=number-of-distinct-pipelines-per-agent, not single-source
   max-flow.
3. **Should the receipt be online (recomputed as the task stream
   reveals) or offline (computed once at preprocessing)?** Currently
   offline at `TaskScheduler::initialize`. The framework's
   `𝕀_n^∗` is the present at degree n; growing n ≡ literal time
   creation (anchor §9). Does that imply the receipt grows as tasks
   reveal?

### Why it matters

Iron is `3.64×` behind virtual-best — single largest score gap.
Whether the framework supports "one pipeline per agent on dense maps"
determines whether we should pursue (A) wider K via better
multi-commodity flow, (B) per-agent home-pipeline assignment that's
re-balanced as tasks reveal, or (C) drop the receipt approach for
iron entirely and use a different OPOCH primitive.

### Default if unanswered

Continue with K=256 single-source max-flow. Add an A2.2-iron-experiment
that tries true multi-commodity flow (Suurballe per agent) as a
dedicated session. Don't claim framework alignment for that experiment
until it's confirmed.

---

## Q2 — Forcing operator K under continuous-tick action commitment 🟠

### Context

Phase 3 (`crates/kernel-core/src/forcing/`, commits `54e3a90` +
`d71c54c`) implemented `K_{Π,G}: Prefix → Verdict ∈ {Dead, Fixed,
Forced, Live}` per `02_engg_anchor.md` §7, exercised on the
`CounterWorld` toy (discrete actions, immediate state transitions).

LoRR's 2026 action model has continuous-tick semantics — each `FW`
takes `d ∈ [3, 10]` ticks via the counter. Once a robot starts FW it
is committed: it cannot switch action until the counter reaches `d`.

### Ask

For an in-flight LoRR action (counter `c ∈ [1, d-1]`):

1. **Does `K(π)` re-evaluate every tick, or only on discrete action
   boundaries?** Per anchor §11 every exact action is `g_S` finite-support
   negation. A single FW becomes `d` consecutive `g_S` applications
   (one per tick, where each tick's `S` is the bit-set encoding the
   real-position update)? Or is FW a single `g_S` with `S` being a
   richer encoding (cell-pair plus counter-completion bit)?
2. **`K(π) = forced(b)` says bit `b` is fixed — but if action is
   committed mid-counter, is the fixed bit (a) the action choice,
   (b) the cell-arrival bit, or (c) something else?** The natural
   reading is (a): once committed, action is forced. But (b) is also
   true: cell arrival is forced too, just delayed. Both are forced;
   the framework's notion of "the" forced bit is unclear here.
3. **STOP under delay** — when a robot is delayed (Bernoulli/Poisson),
   the executor issues STOP, counter freezes. Is this a `K(π) = live`
   classification (uncertainty about resumption tick) or a
   `K(π) = forced` (the delay event is committed, just unreadable)?

### Why it matters

A2.2 (full Dantzig-Wolfe substrate) needs to know which substrate
predicates `K` is querying mid-action. If K only fires at discrete
action boundaries the substrate is `O(simulation_horizon / d)` steps;
if every tick the substrate is `O(simulation_horizon)`. That's a
~10× factor in solve cost on warehouse instances and ~10× on iron.

### Default if unanswered

Implement `K` to fire at action boundaries only. Treat mid-action
ticks as "live but constrained" (no new bit can be fixed during the
counter window). Document the choice in `crates/kernel-core/src/forcing/`
and flag for re-derivation if the core author reads differently.

---

## Q3 — Decomposition strategy for the (x, y, z) ILP at LoRR scale 🔴

### Context

`02_engg_anchor.md` §12 + `07_negation_action_anchor.md` §17 specify
the LoRR substrate as a binary ILP:

```
x_{r,v,t} ∈ {0,1}  — robot r at vertex v at tick t
y_{r,u,v,t} ∈ {0,1}  — robot r uses transition u→v at tick t
z_{r,k,t} ∈ {0,1}  — task k completed by r at tick t
solve: lexmin argmax Σ z subject to legality + collision + swap + horizon
```

For iron's `R=10000`, `|V|=3.4M`, `H=60000`, the variable counts:
- x: `R × |V| × H = 2.04 × 10^15`
- y: at least `R × 4 × H = 2.4 × 10^9` (4-connected)
- z: `R × K × H` where K = task count

This is many orders of magnitude beyond any LP solver's tractable
size. CLAUDE.md §5.2 already calls for Dantzig-Wolfe column generation
with HiGHS as the master solver.

### Ask

1. **What is the prescribed decomposition for LoRR-scale instances?**
   Audit register A2.2 says "master at cell level, pricing per-agent
   oriented shortest path." Is per-agent pricing the framework's
   canonical decomposition, or is it an engineering shortcut? The
   `01_problem_formulation.md` §6.3 hints at it but doesn't argue
   from anchors.
2. **Is column generation lossless w.r.t. the framework's `lex-min
   argmax`?** Branch-and-price gets exact integer optima; pure CG
   (LP relaxation) doesn't. Which does the framework consider the
   canonical optimum?
3. **The framework says actions are finite-support negations
   (`g_S`).** What is the support `S` for the LoRR transition
   variable `y_{r,u,v,t}`? Naively `S = {bit-position-of-y_{r,u,v,t}}`
   in some Walsh-encoded universe — but that's a single-bit support.
   Real LoRR transitions affect multiple bits (x_{r,u,t} drops,
   x_{r,v,t+1} sets, counter advances). So `|S| ≥ 3` for every FW.
   Does the framework support `|S|` of order `H` (full-trajectory
   negation) for column-generation columns? If yes, the parity
   identity `χ_A(g_S ε) = (-1)^|A∩S| χ_A(ε)` may dominate solve
   time for large `|S|`.

### Why it matters

A2.2 is the principled OPOCH path to maximum score. Without a clear
decomposition strategy, we're choosing between:
- Engineering pragmatism (Dantzig-Wolfe per-agent pricing — fast, may
  not be canonical)
- Theoretical purity (full Walsh-coefficient extraction over the
  whole `(x,y,z)` space — intractable at LoRR scale)
- Hybrid (column generation in `(x,y,z)` space, with Walsh verification
  on the residual — possibly principled, definitely complex)

### Default if unanswered

Pursue Dantzig-Wolfe column generation per CLAUDE.md §5 + audit A2.2;
treat HiGHS dual cuts as the OptimalityPASS half of the receipt.
Document this as an engineering specialization that approximates the
framework's prescription but doesn't claim equivalence.

---

## Q4 — Walsh decomposition of the 2026 geometric collision predicate 🟠

### Context

B1 (`docs/lorr/06_geometric_collision_model.md`) derived the 2026
square-bubble overlap predicate from `start-kit/src/ActionModel.cpp`:

```
collide(i,j) iff B_i ∩ B_j ≠ ∅
where B_i = [x_i, x_i+a] × [y_i, y_i+a]  (corner-anchored, NOT centered)
```

This is a continuous predicate over real-position coordinates. To
encode in our substrate (`y_{r,u,v,t}` binary variables) we
discretise: for each pair of in-flight transitions
`(y_{r1, u1, v1, t}, y_{r2, u2, v2, t})`, sample `c ∈ {0..d}` and
forbid pairs where bubbles overlap at any sample.

The result is a forbidden-pair clique constraint:
`y_{r1, u1, v1, t} + y_{r2, u2, v2, t} ≤ 1` for every (i,j) pair in
the collision set `𝒞(t)`.

### Ask

1. **Per anchor §11 every exact action is `g_S`. What is the
   finite-support negation associated with the bubble-overlap
   predicate?** The collision check itself is a Boolean-valued
   observable on `(x_{r1,v1,t}, x_{r2,v2,t}, counter, action)`; its
   Walsh expansion has support of order `O(|cells|² × |actions|²)`.
   That's a huge `|A|`, hence huge energy `E(F) = λ |A| F̂(A)²`.
2. **Is there a low-rank Walsh approximation of bubble-overlap that
   the framework prefers?** E.g. the predicate equals 1 iff
   `|x1 - x2| < a` AND `|y1 - y2| < a` — this is a 2D L∞-ball
   indicator, which has known Walsh structure. Does the framework
   suggest decomposing the substrate's collision constraints along
   that 2D structure rather than as a flat clique-set?
3. **The framework's `OptimalityPASS` (per `02_engg_anchor.md` §15.6)
   requires a verifiable cut — a dual hyperplane separating the
   feasible polytope from infeasibility.** With `|𝒞(t)|` clique
   constraints the dual variable space is exponentially large in the
   collision count. **Does the framework prescribe a specific cut
   form** (e.g. clique-vector summation, polytope facet, Walsh-mode
   parity argument) for receipt verification?

### Why it matters

Receipt verification (`A4` in audit register) needs the cut to be
checkable in receipt-bytes, not regenerated from scratch. If the
collision predicate has a closed-form Walsh decomposition we can ship
the cut as a small set of Walsh coefficients. Otherwise we ship the
full dual vector (potentially MB-scale per submission).

### Default if unanswered

Encode collisions as a flat clique-constraint set; ship dual values
from HiGHS as the cut representation; rely on a "replay the cut by
re-evaluating the ILP" verifier rather than a Walsh-parity verifier.

---

## Q5 — Online vs offline receipt under the "task distribution" axis 🟠

### Context

Per the eval page (`docs/lorr/07_evaluation_environment_and_scoring.md`
§3): "Task distribution: Random or Distance-based — How tasks are
sampled from the map." Combined with "Errands per task: 2-5" and
"As robots complete tasks, more will be revealed", the task stream
is **online and non-stationary**.

A6's per-map receipt extracts top-K hotspots from the .tasks file
(visible to participant code at preprocessing). But the .tasks file
is the **initial reveal**; subsequent tasks reveal as completions
happen. Distance-based sampling means the task hotspots may shift
as agents complete the initial cluster.

### Ask

1. **Is the framework's `MapClosureReceipt` valid only at degree n
   where `n = |first-revealed tasks|`, or does the framework support
   receipt growth as tasks reveal?** The anchor §9 "time creation"
   identity says `𝕀_{n+1} = [[𝕀_n, ε𝕀_n], [ε𝕀_n, 𝕀_n]]` — so
   adding a primitive sign extends the receipt by doubling. Does the
   framework prescribe receipt-doubling per task reveal?
2. **What is the right sign assignment `ε^∗_{n+1}` for a newly-revealed
   task?** Naive: `ε^∗_{n+1} = +1` for "task is to-be-completed",
   `-1` for "task is completed". But in LoRR every newly revealed
   task starts as to-be-completed, so all new signs are `+1`.
   That collapses the matrix's rank-1 idempotent structure.
3. **Should the scheduler's pipeline-bias re-rank when the receipt
   updates?** Currently we cache pipeline-per-robot at
   `initialize`-time. After 1000 ticks of completions, the receipt's
   pipelines may be stale.

### Why it matters

This is the bridge between framework's "time = matrix growth" claim
and LoRR's "tasks reveal online" reality. A correct receipt-update
discipline could get us 10-30% more score on long-horizon instances
(simulation = 60K ticks, plenty of time for receipt staleness to bite).

### Default if unanswered

Recompute the receipt every `~5000` ticks (rough heuristic — covers
~1/12th of max simulation horizon). Cache between recomputes. Don't
claim framework alignment for the recompute interval; it's an
engineering choice.

---

## Q6 — Robust receipt under hidden delay parameters (B2) 🟡

### Context

Audit B2 noted: the LoRR eval hides numeric `delayConfig` parameters;
only `env->delay_event_distribution` (string: "bernoulli" or
"poisson") and `env->delay_time_distribution` (string: "uniform" or
"gaussian") are exposed.

Anchor §13 (Born rule) says probability `p_i = |a_i|² / Σ|a_j|²`.
Anchor §14 (second law) handles unresolved-distinction count via
`ΔS_n = k_B h_n ln 2`.

The LoRR delay model is a stochastic disturbance to the deterministic
substrate: each agent at each tick has prob `p` of pausing for
`d_delay ∈ [low, high]` ticks.

### Ask

1. **Is the framework's prescription for stochastic dynamics a
   chance-constrained substrate (substrate variables become
   probability-vectors), or is it a worst-case substrate (treat
   worst delay as always-on)?** Both are valid robust formulations
   in OR. The framework's anchor doesn't pick.
2. **The Born rule is squared mode-weight. Is delay-event probability
   `p` a Walsh coefficient on a specific support, or is it the actual
   p in `Bernoulli(p) `?** If the former, our substrate should
   include a Walsh-mode for "delay event" with coefficient `√p`; if
   the latter, the substrate is just deterministic with a
   probability-weighted score adjustment.
3. **Should we treat the hidden numeric parameters (specific `p`,
   specific delay range) as `s_∗` we cannot read directly, or as
   external entropy that's not part of the kernel's distinction
   algebra at all?** The former implies our solver is missing data
   to compute the canonical optimum; the latter implies we
   marginalize over the hidden parameter space.

### Why it matters

Closing B2 properly is the difference between a deterministic-only
OPOCH solver (current) and a robust solver. Robustness probably
adds 5-15% on iron and the warehouse fixtures (long horizons +
moderate delay probability mean delay-pessimism kills throughput).

### Default if unanswered

Treat delay events as worst-case observed at runtime: when an agent
delays, retroactively recompute its completion time. Don't try to
precompute robust receipts. Defer principled robustness to a
dedicated A2.2-robust session.

---

## Q7 — Line Honours strategy under relative scoring 🟡

### Context

Per eval page (`07_evaluation_environment_and_scoring.md` §4): score
is `Σᵢ your/best`. Line Honours is awarded to the team contributing
the most best-known solutions to the virtual best across all
instances.

Two strategies:
- **Specialise:** be #1 (= virtual best) on a small set of instances.
  E.g. focus on the 3 warehouse fixtures, ship a custom warehouse
  solver, win Line Honours via warehouse-specific dominance.
- **Generalise:** be top-3 on every instance. Highest total score
  for the grand prize, but Line Honours possibly won by a
  warehouse-specialist team.

### Ask

The framework gives `𝕀_{Π_map, G}` per map — there's no "all maps
at once" object that would justify Generalise. Does the framework
favour per-instance optimization (per-`Π_map` solving)?

### Why it matters

Resource allocation across the remaining 88 days. If specialise is
the answer, agent-hours go to iron + warehouse depth. If generalise
is the answer, agent-hours spread across all 11 instances.

### Default if unanswered

**Specialise: prioritize iron (highest single-instance gap) +
fulfill-* (highest absolute task volume).** Anchor §16 says "no
class priors. No templates." — that argues against generalise (which
amounts to "all instances are equally weighted").

---

## Q8 — Receipt rebuild vs incremental update under matrix-growth identity 🟢

### Context

Anchor §9: `𝕀_{n+1} = [[𝕀_n, ε𝕀_n], [ε𝕀_n, 𝕀_n]]`. This is a
specific block-Hadamard recursion, not an arbitrary matrix update.

Receipt updates (per Q5) ought to follow this recursion. But our
current `closure_receipt.rs` rebuilds the receipt from scratch via
Edmonds-Karp — it doesn't preserve the prior receipt's structure.

### Ask

If the framework's receipt-update is the block-Hadamard recursion,
**what does that prescribe in network-flow terms?** Adding a single
emitter or a single sink should update the max-flow incrementally
via the augmenting-path tree from the previous flow. That's known
in the OR literature as "incremental max-flow" (Schreiber/Kosaraju).
Is the framework's prescription **exactly that**, or is it a
different incremental flow algorithm?

### Why it matters

Online receipt updates (Q5) need an incremental algorithm to fit in
the planning episode's time budget (250-5000 ms). Full rebuild via
Edmonds-Karp on iron's graph takes ~seconds. If the framework
prescribes a specific incremental form, we implement that.

### Default if unanswered

Use Schreiber-style incremental max-flow when the receipt's emitter
or sink set changes by a small amount; full rebuild when the change
exceeds 10% of the set size.

---

## Q9 — Action algebra on the executor's per-tick GO/STOP 🟢

### Context

Audit A10 (added in `docs/lorr/07_evaluation_environment_and_scoring.md`
§7): we want to modify `src/Executor.cpp` to issue smarter STOP
decisions. Per anchor §11, every exact action is `g_S`. The executor's
GO/STOP per tick should be expressible as `g_S` for some specific S.

### Ask

1. **For a robot mid-FW (counter `c ∈ [1, d-1]`), what's the support
   `S` of the GO action?** Naive: `S = {counter-bit}`, single-bit
   negation that flips the counter parity. But the counter is not a
   single bit — it's a 4-bit integer. Does the framework prescribe
   bit-encoding the counter and treating GO as `S = {LSB}`, or
   treating the whole counter as one degree of the matrix and GO as
   a multi-bit `S`?
2. **STOP is the identity on the counter (`g_∅` since no bit flips).**
   Is the identity action `g_∅` always a no-op in the framework's
   action group, or does it have semantic content (e.g. "the whole
   chooses not to advance")?

### Why it matters

A10 (executor preemption) is high-leverage on dense maps. Without a
clear framework story for GO/STOP-as-finite-support-negation, the
executor logic falls back to engineering heuristics — which is
exactly what `CLAUDE.md` §4 forbids.

### Default if unanswered

Treat GO as `g_S` with `S = {counter-LSB}` (multi-bit if counter
needs higher bits flipped on completion); treat STOP as `g_∅` no-op.
Implement A10 with these choices and document that the encoding
choice is engineering-driven.

---

## Q10 — When to stop tightening and switch to A2.2 🟡

### Context

Current trajectory:

- Submission #2 (default planner): 6.941
- Submission #3 (receipt-biased scheduler, warehouse only): 6.969
  (+0.028)
- Submission #4 (per-map receipts, all 7 maps via A6 + A6.7
  prioritized): expected +0.05 to +0.20
- A8/A9/A10 (preprocessing exploitation, planner intervention,
  executor preemption): expected +0.10 to +0.30 each

A2.2 (full Dantzig-Wolfe) is the principled answer — but it's a
multi-week solo build with high implementation risk.

### Ask

The framework prescribes the principled answer (A2.2) — but it
doesn't prescribe **when to abandon the receipt-tuning track in
favour of A2.2**. With finite agent-hours and 88 days remaining,
this is a strategy decision the anchors don't address.

### Why it matters

If receipt-tuning saturates around 9.0 / 12 (== ~75%) we should
switch to A2.2. If it saturates at 11.0 / 12 (== ~92%) we don't
need A2.2.

### Default if unanswered

After A6 + A8 + A9 + A10 land (estimated 4 sessions), measure the
score plateau. If plateau ≥ 10.0, defer A2.2 to post-deadline. If
plateau ≤ 9.0, start A2.2 immediately.

---

## Q11 — Maze-A and Room-A: small-fixture noise 🟢

### Context

Maze-A (78 tasks, 0.473) and room-A (**2 tasks**, 0.482) have
absurdly small task counts. A single completion changes the score
by `1/best_tasks_finished` which is enormous percentually.

### Ask

Are these instances **noise** (small-sample-error in scoring) or
**signal** (some specific feature of the map matters)? The framework
treats every instance as its own packet; but small-instance variance
can dominate the strategic signal.

### Why it matters

Engineering effort allocation. If maze-A and room-A are noise we
should pin them to default and focus elsewhere.

### Default if unanswered

Pin maze-A and room-A to default behaviour. Focus optimization on
maze-B (126 tasks), room-B (467 tasks), the warehouse fixtures, and
iron. Re-evaluate after one strong submission.

---

## How to relay these questions

Suggest dvcoolster relay this doc to the core authors as a single
batch. Each question is structured so the author can answer one
without context for the others. Order:

1. Q1, Q3, Q4 (blocking submission progress)
2. Q2, Q5, Q6 (next-session work blocked)
3. Q7, Q10 (strategy)
4. Q8, Q9, Q11 (future-session)

A short answer per question (1-2 paragraphs) will unblock several
weeks of work. A "no anchor prescription, use engineering judgement"
answer is fine and just lets us proceed without false framework-
alignment claims.

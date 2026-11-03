# MAPF or LoRR Kernel Formulation, Gauge-Symmetric First Version

## 0. Purpose

This document is the handover formulation for the MAPF or LoRR warehouse packet family that the exact kernel should consume.

Assume the reader already has the warehouse problem setup, simulator semantics, and instance constants. This document does not repeat those raw facts except where they matter for formulation.

This document does four things:

1. defines the packet family for warehouse MAPF or LoRR,
2. states what is objective, what is gauge, and what is not gauge,
3. defines the first closure-oriented abstraction for the unlabeled throughput case,
4. separates the generic kernel from the warehouse-specific adapter.

This is a first implementation formulation. It is not a proof of total local closure.

## 1. Base problem family

We study online finite-horizon warehouse control on a traversable grid graph with synchronous robot actions, collision constraints, task-order constraints, and throughput objective. For instance constants (map dimensions, agent count, horizon, task model, scoring, conflict semantics, simulator tick order), see `00_problem_setup.md`. The default benchmark is `warehouse_large` (500×140, 10,000 agents, T=5,000 ticks, 100% E→S task stream, pool size 15,000, SOTA 154,834).

At any current tick (t), the solver sees:

* current robot microstate,
* current opened tasks and lock state,
* current visible unopened task pool,
* remaining horizon,
* exact simulator semantics.

The kernel operates in **optimization-substrate mode** (per `02_engg_anchor.md` §8.2): for a bounded window of length H, it solves the full window-ILP offline and produces a complete H-tick canonical schedule. The adapter chooses how many actions to commit before re-solving — committing one action per window is MPC-style; committing all H actions is open-loop. That choice is an adapter policy, not a kernel concern. The kernel's contract is *one window, one canonical optimum, one receipt*.

The primary objective is:

[
\max ; \text{additional task completions over the chosen horizon.}
]

Equivalent decision form:

[
D_K(\sigma_t,U_t,H)=1
\iff
\exists \pi \text{ of length } H \text{ that completes at least } K \text{ more tasks.}
]

Equivalent optimization form:

[
\operatorname{OPT}(\sigma_t,U_t,H)
==================================

\max_{\pi \in \Pi_H(\sigma_t,U_t)} \mathrm{Comp}(\pi).
]

Here (\mathrm{Comp}(\pi)) is the number of additional completions by the horizon.

The formulation is arbitrary-tick and finite-horizon. Startup is a special case, not the problem itself.

## 2. Packet specialization for warehouse MAPF or LoRR

The packet family conforms to the engineering anchor's packet shape:

[
\Pi_{\mathrm{LoRR}}=(S,A,F,\mathrm{Legal},G,\mathrm{Score},B).
]

Where:

* (S): state space (replay-context domain),
* (A): exact joint action alphabet,
* (F): exact tick transition map,
* (\mathrm{Legal}): joint-action legality predicate,
* (G): goal or decision predicate (terminal-bit / threshold form),
* (\mathrm{Score}): optimization observable (additional task completions over the horizon),
* (B): boundedness contract (finite horizon for the rolling window).

A canonical tie-order over witnesses is part of the adapter-declared objective policy (see engineering anchor §10.1, §15.7).

### 2.1 State (replay context)

The concrete state must include at least:

* all robot positions,
* all robot orientations (the LoRR simulator uses them),
* opened task locks and per-robot task phase,
* visible unopened task pool,
* current tick and remaining horizon,
* completion count.

This is the exact microstate for replay and verification.

### 2.2 Action alphabet

The base alphabet is the simulator's per-robot action set: `FW`, `CR`, `CCR`, `W`. Joint actions are synchronous.

### 2.3 Transition law

`F` is the exact simulator tick order: legality checks, collision rejection, task progression, completion, and pool reveal.

### 2.4 Boundedness

For the first kernel target, boundedness is the finite-horizon rolling window. This makes the per-window optimization packet finite and exact.

Lifelong circulation (the actual LoRR competition target — 5,000 ticks × 10,000 agents with the rolling task stream, per `02_mapf_notes_anchor_faithful.md` note 3) is the eventual target. This formulation is a **deliberately scoped rolling-window reduction**: it produces the canonical optimum of one bounded window. Window-chaining (commit a prefix, then re-solve) does **not** in general realize the lifelong optimum — boundary effects, locking dynamics across window seams, and ignored future-task tradeoffs accumulate. The full lifelong target object lives in note 3; this document deliberately does not claim it.

## 3. Objective semantics

The benchmark objective is throughput only.

Secondary quantities such as distance, fairness, endpoint waiting, aisle balance, or congestion cost are not the score. They may be used internally, but they are not the objective.

So the packet should expose two views.

### 3.1 Decision view

[
D_K(z_t,U_t,H)=1
\iff
\exists \pi \text{ of length } H \text{ with at least } K \text{ additional completions.}
]

This supports threshold decisions and exact yes-or-no receipts.

### 3.2 Optimization view

[
\operatorname{OPT}(z_t,U_t,H)
=============================

\max_{\pi} \mathrm{Comp}(\pi).
]

The least optimizer under tie-order is then

[
W_{\operatorname{OPT}}(z_t,U_t,H)
=================================

\min{\pi : \mathrm{Comp}(\pi)=\operatorname{OPT}(z_t,U_t,H)}.
]

The kernel should support both.

## 4. Gauge structure

The main quotient comes from gauge.

### 4.1 Robot identities

Robot identities are gauge if and only if the objective is identity-neutral.

This is the default throughput case. The score does not care which label completes which task, except through actual microstate and lock state.

If the objective becomes robot-specific, for example weighted productivity, quotas, or fairness by label, then labels are no longer gauge and must remain semantic.

So there are two warehouse packet modes:

* unlabeled or gauge-symmetric throughput packet,
* labeled or identity-sensitive packet.

This document targets the first one.

### 4.2 Task identities

Unopened task identities are partially gauge.

In warehouse_large, all tasks are `E -> S`, the visible pool is dense, and many unopened tasks are operationally interchangeable before assignment. The useful abstraction is not individual unopened task identity, but a histogram over endpoint class and shelf-target class.

Opened tasks are not gauge. Once a task is opened and a robot has progressed into it, lock semantics matter and the exact target structure must remain.

### 4.3 What is never gauge

Do not quotient away anything that the goal-closed algebra `Σ_Π` distinguishes. Concretely:

* exact occupancy at collision-relevant locations,
* opened-task phase and lock state,
* remaining horizon,
* current completion count.

Whether congestion-relevant quantities (endpoint strip occupancy, intersection cell occupancy, etc.) survive the gauge quotient is decided by `Σ_Π`, not by hand.

## 5. Closure substrate (single layer, derived not designed)

Per the engineering anchor, the closure substrate is the **least goal-closed transition algebra** induced by the packet's own semantics:

[
\boxed{
\Sigma_\Pi=\mathfrak M_{\Pi,G}=\mu\mathcal T_G.
}
]

It is constructed by initializing on primitive predicates (occupancy, edge use, task phase, legality, collision, swap, throughput score) and the goal/score themselves, then closing backward through legal transitions until fixed point. There is **no separate "abstract state" hand-designed by the adapter** — the quotient

[
Q_{\Pi,G}=S/\sim_{\Pi,G},
\qquad
s\sim_{\Pi,G}s'
\iff
\forall f\in\Sigma_\Pi:f(s)=f(s'),
]

emerges from the algebra, not from chosen classes. Any feature, pressure, summary, dominance score, or bottleneck quantity is valid only if it is a function of (\Sigma_\Pi). If a desired summary is not in (\Sigma_\Pi), the compiler is incomplete; strengthen it. **Sidecar heuristics are forbidden.**

The substrate exposes (per `02_engg_anchor.md` §7):

* (R_\pi): residual quotient-state set after committing prefix (\pi),
* (R_{\pi b}): child residuals,
* (L_\pi, U_\pi): exact lower/upper bounds on remaining completions,
* (D(\pi)): deadness predicate ((R_\pi=\varnothing) or (U_\pi<\text{required threshold})),
* (K_{\Pi,G}(\pi)): local forcing operator ((\mathrm{dead}, \mathrm{fixed}(v), \mathrm{forced}(b), \mathrm{live})).

### 5.1 Deadness

(K(\pi)=\mathrm{dead}) when (R_\pi=\varnothing) or when (U_\pi) cannot reach the goal threshold within remaining horizon.

### 5.2 Dominance

For max throughput:

[
U_{\pi b'}<L_{\pi b}
\Rightarrow
\text{branch }b'\text{ is dominated by branch }b.
]

### 5.3 Forced descent

A branch is forced only when closure proves it. All competing branches are dead or dominated. This formulation does not assume every step is forced; the kernel commits whatever K reports and falls into optimization-substrate mode for unresolved residuals.

### 5.4 What Σ_Π absorbs

Per `02_mapf_notes_anchor_faithful.md` note 3 §5, the substrate must absorb every operationally non-gauge LoRR complication as substrate constraints — not as solver-side heuristics:

* **starts** (initial robot placement, including orientation),
* **target choice** (which E to head to next; which S for the assigned task),
* **rolling tasks** (per-window: the visible task pool snapshot; per `00_problem_setup.md` §4.1 the pool is size 15,000 with FIFO reveal from 100,000 templates),
* **vertex collision** (\sum_r x_{r,v,t} \le 1),
* **edge-swap collision** (\sum_r y_{r,u,v,t} + \sum_r y_{r,v,u,t} \le 1),
* **queueing and congestion** (emerge from the collision constraints — the binding constraint at SOTA-scale density per `00_problem_setup.md` §10.4),
* **bottlenecks** (E-strip access, basin mouths, intersection cells; encoded via the same vertex/edge capacities),
* **return-to-E** (post-completion repositioning is part of the next task's leg 1, not a separate phase),
* **task assignment** (the cross-agent lock; phase transitions; z_{r,k,t} link to x_{r,S_k,t}),
* **task lock semantics** (`idx_next_loc` monotonicity, cross-agent exclusivity).

If a desired summary or pressure quantity is not derivable from these, **the substrate is incomplete** — strengthen it. Sidecar heuristics are forbidden (per `02_engg_anchor.md` §15.4 internality test).

## 6. Constructive form (time-expanded ILP)

For warehouse MAPF/LoRR, the constructive instantiation of (\Sigma_\Pi) is the time-expanded resource-task ILP described in `02_engg_anchor.md` §12:

[
x_{r,v,t},\quad y_{r,u,v,t},\quad z_{r,k,t},\quad q^{\mathrm{phase}}_{r,k,t}.
]

with constraints encoding initial positions, position uniqueness, transition law, vertex collision, edge-swap exclusion, task pickup/delivery, and phase transitions. The canonical optimum is

[
(x^\star,y^\star,z^\star,q^\star)
=
\operatorname{lexmin}
\arg\max_{\mathcal P_\Pi}\sum_{r,k,t}z_{r,k,t}.
]

Robot positions are read directly: (\mathrm{pos}^\star(r,t)=v\iff x^\star_{r,v,t}=1). Paths are decoded by gauge-aware decomposition.

### 6.1 Phase variable enumeration

Per `00_problem_setup.md` §8 (task assignment semantics, keyed on `idx_next_loc`), each (robot, task) pair has **four** phases:

[
q^{\mathrm{phase}}_{r,k,t}\in
\{\mathrm{unassigned},\ \mathrm{assigned\_reassignable},\ \mathrm{locked\_wip},\ \mathrm{completed}\}.
]

| Phase | `idx_next_loc` | Reassignable? | Cross-agent lock |
|---|---|---|---|
| unassigned | (no binding) | n/a | n/a |
| assigned_reassignable | `0` | yes | no (any robot may take) |
| locked_wip | `> 0`, `< len` | **no** | **yes** (cross-agent) |
| completed | `>= len` | n/a | n/a (auto-freed) |

The `assigned_reassignable` phase is operationally significant: the planner may swap tasks across robots until any robot has visited the task's E cell. After that, the task is irrevocably bound to that robot.

`02_mapf_notes_anchor_faithful.md` note 3 §5 collapses the first two phases into a single `unassigned` state. The four-state model above is the one that matches the simulator semantics; the adapter must implement it.

### 6.2 Cross-agent lock constraint

Once any robot enters `locked_wip` for task k, the lock is exclusive across robots and persistent until completion. The substrate must enforce:

[
\forall k, t:\quad \sum_r q^{\mathrm{locked\_wip}}_{r,k,t}\le 1,
]

[
q^{\mathrm{locked\_wip}}_{r,k,t}=1\ \Rightarrow\ q^{\mathrm{locked\_wip}}_{r,k,t+1}=1\quad\text{until}\quad z_{r,k,t'}=1\ \text{for some }t'\le t+1.
]

Lock violations cause the simulator to reject the entire schedule (`schedule_errors++`, previous schedule retained). This is a hard constraint, not a soft preference. The substrate encodes it; the kernel does not rely on the adapter "happening to avoid" it.

### 6.3 Cell-level master, oriented pricing (Dantzig-Wolfe)

For the recommended Dantzig-Wolfe decomposition (per `02_mapf_notes_anchor_faithful.md` note 1 §6-7 and `CLAUDE.md` §5.1), the variable scope splits cleanly:

* **Master**: x_{r,v,t} is **cell-level**. v ∈ V ranges over map cells, **not** (cell, orient) pairs. Resource gadgets (vertex capacity, edge swap, task service) are master-side.
* **Pricing**: per-agent shortest path on the oriented state graph (cell, θ, t, mode) with θ ∈ {E, S, W, N} and `mode` carrying task phase + waypoint progress.

Conflating master variables with orientation is the **carry-state laundering pitfall**: shared resource gadgets at cap=1 in a flat oriented LP let flow exit a gadget in a different (orient, carry) state than it entered, producing illegal pickups-from-nothing and roughly doubling LP throughput vs. the simulator. This was verified empirically on a 4×4, H=5 instance. The master/pricing split is the only correct shape; flat oriented LPs with resource gadgets are **not** equivalent.

This is the single most consequential implementation choice in the adapter. The substrate builder must commit to it explicitly; do not treat it as an optimization detail.

## 7. Identity-neutral and identity-sensitive variants

This packet family should be implemented in two variants.

### 7.1 Gauge-symmetric throughput variant

Use unlabeled abstraction wherever the objective is invariant under robot permutation.

This is the default first target.

### 7.2 Identity-sensitive variant

If the objective depends on specific robot labels, then labels remain semantically active and the quotient is refined accordingly.

The same kernel still works. The adapter changes.

## 8. What belongs in the generic core

The generic core implements the engineering anchor's two-mode kernel (`02_engg_anchor.md` §8):

* canonical packet hashing and self-delimiting serialization,
* closure-algebra construction `Σ_Π = μT_G` from packet primitives (or invoke adapter's specialized substrate builder when supplied),
* quotient construction `Q_{Π,G}`,
* local forcing operator `K_{Π,G}(π)` for replay-and-isolation mode,
* optimization-substrate solve `lexmin argmax c^T x` over `P_Π` for ILP mode,
* receipt emission with replay verification + upper-bound certificate.

The generic core does not contain warehouse-specific heuristics.

## 9. What belongs in the warehouse adapter

The warehouse adapter contains all warehouse-specific math, all of which must be functions of the packet semantics:

* concrete replay semantics (parser + simulator-equivalent `tick`),
* primitive predicate enumeration over `(x_{r,v,t}, y_{r,u,v,t}, z_{r,k,t}, q^{phase}_{r,k,t})`,
* canonical serialization,
* time-expanded ILP substrate builder `(P_Π, c_Π, A_Π, b_Π, ℓ_Π, u_Π)`,
* exact gauge quotient over robot identities (anonymous-flow form),
* lower/upper bound functions derived from `Σ_Π`,
* dominance tests derived from `Σ_Π`,
* optimization-substrate solver (recommended: Dantzig-Wolfe column generation; for small windows direct ILP suffices),
* dual / cut certificate for the upper-bound half of optimality,
* replay verifier matching the C++ start-kit's tick semantics bit-exactly.

Every quantity must be a function of `Σ_Π`. Anything not — strengthen the substrate, do not add a heuristic.

## 10. First implementation target

The first version should land:

1. exact bit-exact replay of the C++ start-kit's tick semantics,
2. exact gauge quotient over robot identities for the throughput objective,
3. exact opened-task phase and lock state in the substrate (four phases per §6.1; cross-agent lock per §6.2),
4. time-expanded ILP `(x, y, z, q^{phase})` per `02_engg_anchor.md` §12, with cell-level master + oriented pricing per §6.3,
5. lower and upper bounds derived from the substrate,
6. dominance pruning,
7. ILP optimization solve (Dantzig-Wolfe column generation for scale, direct ILP for small bounded windows),
8. replay verification + dual cut certificate in the receipt.

The upper-bound certificate (item 8) has two named tiers:

* **Tier 1: static map-level cuts** — warehouse_large = 352/tick, sortation_large = 620/tick (per `02_mapf_notes_anchor_faithful.md` note 3 §8). Weak (loose by ~170× vs. SOTA on warehouse), instantly available, valid as a lifelong upper bound. Use for sanity and lifelong receipts.
* **Tier 2: per-window LP dual / cut certificate** — extracted from the master LP at solve time. Tight for the per-window optimum. Required for `OPTIMAL` status on a window receipt (per `02_engg_anchor.md` §15.6).

This is a complete kernel for the bounded-window throughput packet. Lifelong circulation (window chaining) is the next layer above.

## 11. What this formulation does not claim

It does not claim:

* a total exact local closure operator,
* one-bit forced descent at every step,
* a proof that the first abstract state is value-sufficient,
* a proof that search disappears.

It is the right first domain formulation for deriving those results.

## 12. Final statement

The warehouse MAPF or LoRR family is an online finite-horizon throughput-maximization packet family with exact replay semantics, identity-neutral default objective, exact opened-task lock semantics, and a closure substrate `Σ_Π = M_{Π,G} = μT_G` derived from the packet's own primitive predicates by backward closure through legal transitions. The constructive instantiation is the time-expanded resource-task ILP. The kernel implements the engineering anchor's two-mode pipeline: replay-and-isolation (K operator) for finite transition windows, and optimization substrate (lex-min argmax over `P_Π`) for the throughput solve. Verification is `ReplayPASS ∧ DualPASS`. Congestion, queueing, and bottlenecks are absorbed inside `Σ_Π` as capacity constraints; they are not separate side objects.

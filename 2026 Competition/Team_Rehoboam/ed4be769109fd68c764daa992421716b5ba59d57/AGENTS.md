```markdown
# Project Overview

This repository implements a high-performance MAPF planner for the League of Robot Runners (LoRR).

The optimization target is not classical SOC optimality.
The primary objectives are:

- throughput
- congestion mitigation
- deadlock reduction
- large-scale scalability
- runtime stability
- robustness on hidden benchmark maps

Future evaluations should always assume:
- hidden maps similar to `guess_errands`
- high-density traffic
- narrow corridors
- dynamic congestion propagation
- strong local interaction between agents

The planner should prioritize traffic efficiency over shortest-path optimality.

---

# Core Research Philosophy

Do NOT treat new strategies as isolated plug-in modules.

Algorithmic improvements must be:
- coupled
- coordinated
- mutually complementary

A new strategy should not simply be appended into the existing pipeline.

Example:

Old system:
A + B

New strategy:
C

If:
- C is effective for congestion mitigation
- but A + C performs poorly

Then:
- consider replacing A with D
- evaluate whether D + C forms a better coupled architecture

The goal is system-level coordination rather than local module accumulation.

Necessary architectural replacement is allowed.

Do not preserve old modules merely for compatibility.

---

# Congestion-Oriented MAPF Philosophy

The planner must treat congestion as a first-class optimization target.

The objective is NOT merely collision avoidance.

The planner should:
- predict congestion
- diffuse traffic flow
- reduce hotspot formation
- avoid corridor saturation
- reduce bidirectional blocking
- minimize local waiting cascades

Preferred philosophy:

Global traffic guidance
+
Local reactive conflict resolution

---

# Current Preferred Research Directions (2026)

Important:
The following directions should be actively investigated through:
- papers
- open-source projects
- competition reports
- recent MAPF literature
- traffic-flow optimization literature

Preferred directions include:

- Traffic-aware PIBT
- Anytime LaCAM
- Real-Time LaCAM
- RHCR
- congestion heatmap guidance
- dynamic edge penalty
- reservation-based congestion diffusion
- adaptive waiting penalties
- flow-aware heuristics
- rolling-horizon replanning
- traffic-map-guided routing

Avoid excessive dependence on:
- deep CBS trees
- expensive global optimal search
- heavy offline planning

Scalability and throughput are more important than optimality.

---

# Hidden Benchmark Assumption

Future benchmark maps are expected to resemble:
- guess_errands
- warehouse-like layouts
- corridor-dense structures
- high-intersection traffic maps
- partially symmetric bottlenecks

All strategies should be designed under this assumption.

Do NOT overfit to current visible maps only.

Strategies must generalize to:
- unseen congestion patterns
- unseen traffic distributions
- unseen structural bottlenecks

---

# Map-Aware Design Requirement

New strategies must fit the structural characteristics of the target maps.

Different maps may require:
- different congestion policies
- different routing biases
- different deadlock handling methods
- different traffic diffusion methods

Map topology should influence:
- heuristic design
- priority policy
- replanning trigger
- waiting policy
- traffic penalty policy

Avoid one-size-fits-all designs.

---

# Architectural Coupling Requirement

When introducing new modules:

Always analyze:
- whether existing modules conflict with the new strategy
- whether old heuristics suppress the effectiveness of the new module
- whether priority systems remain compatible
- whether replanning frequency still matches the traffic policy

New modules may require:
- replacing old heuristics
- modifying planner scheduling
- redesigning local conflict handling
- restructuring traffic cost propagation

System-level consistency is mandatory.

---

# System Integrity Requirement

All newly introduced logic must preserve the integrity of the original benchmark framework.

The following behaviors are strictly prohibited:

- modifying core system rules to favor newly added algorithms
- altering benchmark interfaces solely to make new modules function correctly
- changing original evaluation assumptions for easier optimization
- bypassing existing planner constraints through system-level edits
- modifying simulator behavior to artificially improve planner performance
- changing hidden framework logic to inflate evaluation scores
- weakening conflict rules, reservation rules, or execution constraints
- introducing non-generalizable shortcuts targeted at specific benchmark cases

New strategies must operate under the original system constraints.

Algorithmic improvements should emerge from:
- better planning logic
- better congestion management
- better traffic coordination
- better replanning policies
- better scalable heuristics

rather than from modifying the underlying evaluation environment.

Code modifications should:
- extend the planner
- enhance coordination mechanisms
- improve decision quality
- improve adaptability

but should NOT:
- redefine benchmark behavior
- alter competition assumptions
- manipulate evaluation logic
- introduce hidden rule modifications
- hardcode map-specific exploits

If a newly proposed module only works after modifying the original system logic,
the module design itself should be reconsidered.

Planner performance must come from genuine algorithmic improvement,
not from altering the surrounding infrastructure.

---

# Engineering Guidelines

Before finalizing any modification:

- compile the project
- ensure benchmark compatibility
- verify runtime stability
- verify no severe deadlocks are introduced
- verify throughput is not degraded

Avoid:
- excessive computational overhead
- unstable random behaviors
- large memory expansion
- heavy global synchronization

Prefer:
- lightweight online adaptation
- local traffic awareness
- scalable distributed behaviors
- incremental replanning

---

# Research Workflow Requirement

Before implementing important algorithmic changes:

Actively search for:
- recent MAPF papers
- related traffic-planning literature
- warehouse robotics systems
- AMHS/OHT scheduling systems
- open-source MAPF projects
- competition-winning solutions
- congestion mitigation methods

Do not rely only on intuition.

Implementation decisions should be informed by:
- literature
- empirical evidence
- similar systems
- existing successful architectures

---

# Code Modification Principles

When modifying code:

- maintain architectural consistency
- avoid isolated hacks
- preserve scalability
- ensure module interoperability

If the original implementation fundamentally limits the new strategy:
- replacing the original module is allowed
- restructuring is allowed
- redesigning interfaces is allowed

However:

- modifications must remain within the intended planner scope
- benchmark infrastructure integrity must be preserved
- evaluation logic must remain untouched
- system constraints must remain unchanged

Do not force compatibility with outdated logic when it harms system-level performance.

But also do not modify the surrounding framework merely to make a new idea appear effective.

Algorithmic validity must be demonstrated under the original competition environment.

---

# Preferred Optimization Targets

Primary:
- throughput
- congestion reduction
- flow stability

Secondary:
- SOC
- path optimality

The planner should behave more like:
- a traffic management system

rather than:
- a pure shortest-path solver
```

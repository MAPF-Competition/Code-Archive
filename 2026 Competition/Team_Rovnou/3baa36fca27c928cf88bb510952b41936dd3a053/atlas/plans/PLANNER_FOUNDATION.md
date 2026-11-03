# Planner Foundation: Oriented Actions Before Fleet Search

Parent contract: [ATLAS 2026](../IMPLEMENTATION_PLAN.md)
Implements: A1, A2, and the route half of A4

## 1. Purpose

This layer answers one question correctly and quickly:

> From the robot's correct 2026 planning-start state, what legal spatial action
> sequence reaches its next ordered errand while preserving any already
> committed action?

It deliberately does not solve robot-robot ordering. It produces route supply
for the joint layer, together with enough alternatives and metadata to repair
conflicts. The first remote Atlas run must use this layer; it cannot begin with
a cell-only `next_cell -> action` bridge.

## 2. Core state model

### 2.1 Value types

Proposed files:

```text
atlas/core/action.h
atlas/core/orientation.h
atlas/core/robot_state.h
atlas/core/episode_snapshot.h
atlas/map/oriented_topology.h
atlas/route/route.h
atlas/route/route_request.h
atlas/route/oriented_astar.h/.cpp
atlas/route/route_cache.h/.cpp
atlas/route/route_service.h/.cpp
```

`Action` is the Atlas-owned enum `FW`, `CR`, `CCR`, `W`, `NA`. Existing
`atlas::Act` is either promoted to `core/action.h` or aliased from one canonical
definition. There must not be two numeric mirrors.

`RobotState` contains:

```text
robot_id
cell
orientation               // east=0, south=1, west=2, north=3
current_action
counter_count
counter_max
delay_min, delay_max, in_delay
simulation_tick
```

`EpisodeSnapshot` names two robot vectors explicitly:

- `actual_states`: physical states at snapshot time, used by execution and
  reconciliation;
- `planning_start_states`: states predicted after the residual staged queues,
  used as the start of a newly appended planner suffix.

The route service never guesses which one a generic `states` field meant. A
request also carries the residual-queue provenance used to produce its planning
start state.

`BoundaryState` contains only `(cell, orientation)`. It is valid only when
`counter_count == 0` and `current_action == NA`.

`FrozenPrefix` is an optional committed action plus its remaining successful
ticks. It is derived from `RobotState`; callers cannot fabricate a different
spatial action while the counter is nonzero.

### 2.2 Immutability and ownership

- `EpisodeSnapshot`, `RouteRequest`, and published `Route` are immutable.
- A search owns its open/closed arrays and allocator.
- A `RouteCache` publishes immutable entries by generation; replacement builds
  a new entry and atomically replaces a handle.
- Route cursors are executor-owned. The planner receives their values in a new
  snapshot and returns a new route suffix; it never mutates executor queues.

## 3. Exact action semantics

### 3.1 Boundary transitions

For state `(cell, ori)` and grid width `C`:

| action | successor | successful tick cost |
|---|---|---|
| `CR` | `(cell, (ori + 1) mod 4)` | `d` |
| `CCR` | `(cell, (ori + 3) mod 4)` | `d` |
| `FW` | `(cell + delta[ori], ori)` if legal | `d` |

`W` is not a spatial route edge and does not use the motion-action counter.
Planner `W` values are temporal hints: the joint planner may preserve them as
ordering metadata, while the executor normally realizes waiting with `STOP`.
If the executor deliberately stages a `W`, the protected simulator consumes
that staged entry after one actual wait tick. This prevents a hint, staged wait,
and a paused `d`-tick motion from being treated as the same operation.

Forward legality checks both the destination cell and row/column adjacency. In
particular, east from the final column and west from the first column are
illegal even when the linear index remains within the vector.

### 3.2 Mid-action start

If `counter_count > 0`:

1. copy `current_action` into `FrozenPrefix`;
2. keep the discrete cell and orientation used by the simulator;
3. compute the exact real position with `atlas::real_position`;
4. require the spatial route suffix to begin after that action completes;
5. never emit `CR`, `CCR`, or a different `FW` before completion.

The remaining successful ticks are `counter_max - counter_count`. Delays and
executor `STOP` increase wall-clock duration but do not change this value.

If the committed action is `FW`, the route's first boundary state is the forward
destination. If it is a rotation, the first boundary state has the completed
orientation at the same cell.

### 3.3 Goal semantics

An errand is reached only when the robot's discrete `location` equals the target
after an action completes. Passing through a target while mid-forward does not
complete it. Orientation at a target is unconstrained unless future framework
rules explicitly say otherwise.

For a goal cell, all four orientations are terminal. The route service returns
the best terminal orientation plus alternatives when their cost is within the
configured diversity budget. The final orientation matters because it changes
the next errand and conflict cost even though the current errand is complete.

## 4. Oriented topology

`OrientedTopology` is an immutable graph with `4 * free_cells` logical states.
It stores compact successor descriptors rather than heap objects:

- two always-present turn edges;
- one forward edge or `invalid`;
- free-cell index <-> map cell conversion;
- reverse predecessors for exact reverse search;
- component and biconnected/choke identifiers from offline artifacts.

The topology is constructed once in preprocessing and validated against the
map dimensions. It does not include robots, tasks, congestion, delays, or
planner generations.

Memory target is proportional to free cells, not `free_cells * goals`. A packed
state identifier uses `(free_index << 2) | orientation` when the map fits the
chosen integer width.

## 5. Route cost and heuristic

### 5.1 Lexicographic route cost

The base route comparator is:

```text
(successful_action_ticks,
 structural_guidance_penalty,
 predicted_resource_pressure,
 turns,
 stable_tie_key)
```

The first component is exact physical action time: every turn and forward costs
`d`. Guidance and pressure can choose among comparable legal routes but cannot
make a longer route appear physically shorter to an admissible search. The
implementation may use weighted/lexicographic A* only when it reports which
guarantee is active.

Path length is not the global task objective. It is appropriate here only
because this service supplies candidate paths; the joint planner and scheduler
rank completion throughput.

### 5.2 Lower-bound service

The lower bound must include orientation without reproducing the previously
refuted policy of following a raw orientation field as a fleet controller.

Required hierarchy:

1. Manhattan/topological cell lower bound multiplied by `d`;
2. at least one required initial turn when no shortest first move matches the
   current orientation;
3. landmark or portal lower bounds for large maps;
4. exact reverse oriented distance only when the query-volume/memory profile
   makes it profitable.

The lower bound is used to prune search. It never chooses a simultaneous fleet
action by itself, so Bellman ties cannot freeze the fleet.

### 5.3 Goal-cache policy

The full-map-per-goal cache shape is forbidden on extra-large maps. The route
service selects among:

- small maps: complete reverse-oriented table for currently active distinct
  goals, with a hard memory proof;
- medium maps: bounded immutable LRU entries plus landmark bounds;
- large maps: portal hierarchy, local exact search windows, and reconstructed
  suffixes; no `O(map_cells * active_goals)` allocation.

Cache admission uses predicted reuse, build cost, entry bytes, and remaining
memory budget. Cache eviction must not invalidate a published `Route` because
routes store actions, not pointers into distance tables.

## 6. Single-agent search

### 6.1 Baseline algorithm

The A2 baseline is deterministic oriented A*:

1. validate request and derive the post-commit boundary state;
2. return an empty route if the current discrete state already satisfies the
   next errand and there is no committed action;
3. search `OrientedTopology` using the exact action-tick `g` and admissible
   lower bound;
4. check every forward edge against map topology;
5. stop at any orientation of the target;
6. reconstruct an Atlas action vector;
7. prepend committed-action metadata, not a duplicate command;
8. replay the route through `next_state` as a postcondition;
9. return explicit `Found`, `AlreadyAtGoal`, `Unreachable`, or `Deadline`.

An early deadline result may contain a previously validated persistent suffix
from the same start/goal/version. It may not contain a partially reconstructed
or unvalidated path.

### 6.2 Route alternatives

The first vertical slice may return one route. Before joint repair A6, the
service must support a small alternative set generated by one of:

- bounded deviation from the primary route at high-pressure resources;
- k-shortest loopless oriented suffixes;
- repeated search with explicit resource penalties.

Alternatives share an immutable `RouteBundle` and carry distinct resource
signatures. Cosmetic variants with the same directed resource sequence are
deduplicated.

### 6.3 Persistent suffix reuse

At the next planning call, a route survives when:

- task ID and next-errand index are unchanged;
- the observed committed action/cursor is a prefix of the published route;
- map artifact and guidance versions still match;
- no newly adopted joint constraint invalidates its safe prefix.

The service trims the consumed prefix and reuses the suffix. It repairs from the
first invalid resource instead of restarting from the robot's cell. Route
survival is a first-class KPI because repeated full regeneration spends the
online budget without increasing staged depth.

## 7. Ordered errands

The A2 route targets only `task.locations[idx_next_loc]`. It also exposes cheap
look-through metadata for the remaining 1-4 errands:

```text
current-leg lower bound
remaining-chain lower bound
terminal orientation alternatives
estimated chain completion tick
```

Look-through affects scheduler cost and terminal-orientation tie-breaking. It
does not skip or reorder errands. A later route-bundle mechanism may plan across
an errand boundary, but the plan must still let the protected task manager
observe arrival at each ordered location.

## 8. Local guidance contract

Guidance is injected into edge cost through an explicit `GuidanceView`:

- directed lane preference for structural corridors;
- choke-resource occupancy forecast;
- local dynamic edge pressure from Atlas candidate routes;
- no-route/forbidden mask only when topology itself proves the edge invalid.

Each value has units and a bounded maximum contribution. Guidance cannot make
an obstacle legal, erase turn cost, or produce a negative cycle. With all
weights zero, route actions and tie-breaking must be byte-identical to the base
oriented search.

Guidance selection is map-local. Maze and room fixtures need special attention
to one-cell doors and turning space; open maps should not inherit corridor lane
penalties merely because the feature exists.

## 9. Public interface

Illustrative ownership contract, not final syntax:

```cpp
struct RouteRequest {
    RobotState start;
    int task_id;
    int errand_index;
    int goal_cell;
    Deadline deadline;
    ArtifactVersion artifacts;
    GuidanceVersion guidance;
    std::optional<Route> reusable_suffix;
};

struct RouteResult {
    RouteStatus status;
    RouteBundle routes;
    RouteSearchStats stats;
};

class RouteService {
public:
    RouteResult find_routes(const RouteRequest&) const;
};
```

The interface returns values and does not expose open lists, cache pointers, or
framework `State`/`Action` objects.

## 10. TDD contract

Write each failing test before the corresponding algorithm. Required RED cases:

### 10.1 Transition tests

- east/south/west/north forward successors;
- east/west row-wrap rejection;
- CR and CCR from all four orientations;
- durations `d = 3`, `d = 10`, and a generated valid range sample;
- pause and resume every committed action at every intermediate counter;
- a requested different action cannot replace a committed action;
- a planner `W`, staged one-tick `W`, and executor `STOP` have distinct queue and
  counter effects;
- target reached only at action completion;
- exact compatibility with `atlas::next_state` and official simulator fixtures.

### 10.2 Search tests

- straight route, one-turn route, two-turn route, and rotate-in-place optimum;
- obstacle detour where a cell-only heuristic would choose illegal row wrap;
- unreachable goal in another component;
- goal at start;
- post-commit start for mid-FW, mid-CR, and mid-CCR;
- ordered-errand index selects the correct target;
- exact optimal action-tick cost on exhaustively enumerated tiny grids;
- zero-guidance identity;
- persistent suffix trim and invalidation;
- deterministic equality across repeated runs.

Property tests may enumerate all small maps/states; they must report enough
positive legal routes to prevent an all-unreachable false pass.

No RED test is required for a banner string, telemetry formatter, or adapter
field copy. Those use schema/compile/smoke guards.

## 11. Telemetry

Default bounded counters:

- route requests by status;
- expanded/generated states and peak open size;
- lower-bound and cache hit rates;
- route actions by `FW/CR/CCR`;
- route survival calls and survived actions;
- deadline returns with/without reusable suffix;
- alternative bundles and distinct resource signatures;
- bytes held by topology, search arenas, and goal caches;
- wall time p50/p95/p99 by route profile.

Sampled diagnostics include start/goal, selected action cost, turns, resource
penalty, and invalidation reason. They are disabled during score measurements.

## 12. A1/A2 exit gates

Local:

- all transition and exact-small-search tests pass;
- no Atlas core/route include references a legacy implementation;
- sanitizer smoke has no invalid access on randomized maps;
- memory is `O(free_cells + active search)` before optional bounded caches.

Remote screen, before joint optimization:

- Atlas arm is visibly engaged;
- every returned action replays to the requested errand without map violation;
- at least one robot reaches an errand on maze, random, and warehouse smoke;
- planner calls stay within budget with tracing off;
- oriented route construction is not the dominant timeout source.

A2 is not a score gate. Independent routes may collide; A3/A4 must make them
jointly executable before completed-task comparisons are meaningful.

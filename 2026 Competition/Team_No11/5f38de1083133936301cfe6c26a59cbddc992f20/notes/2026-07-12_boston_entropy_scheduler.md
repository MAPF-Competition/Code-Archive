# Boston city scheduler: directional entropy and delivery-aware portal load

Date: 2026-07-12

## Scope

This work stays inside the scheduler track. It does not modify planner,
executor, Entry, TaskManager, or simulator behavior. The target instance is
`city.domain/bos-example_600` on `Boston_0_256.map`.

The trace investigation found long planner-selected waits at narrow city
crossings. A representative case was agent 429 waiting at mouse position
`(88,100)` while older active assignments, including agent 155, repeatedly
entered the crossing. Since scheduler-track code cannot change PIBT priority
or reroute an already-opened task, the scheduler acts before assignment by
avoiding new pickup routes that oppose established traffic.

## Linear directional baseline

The first implementation contracted the grid into 8x8 tiles, projected active
routes onto coarse edges, and charged a candidate's `agent -> pickup` leg for
opposing active flow. Active assignment age is a proxy for the planner's
accumulated priority.

The best linear parameters after a staged sweep were:

```text
topology_tile = 8
directional_weight = 0.1
directional_age_scale = 100
```

A fresh normal-speed `simulationTime=2000`, repeat-3 run produced
`967/977/966`, mean 970.0. The no-repair baseline was `970/968/957`, mean
965.0. An earlier linear run reached mean 979.0, but this did not reproduce;
the conservative current estimate is therefore 970.0.

## Delivery-aware entropy feature

For each topology edge, let `f` and `r` be age-weighted active load in the two
canonical directions. Agents whose task has `idx_next_loc > 0` are already
carrying a task and contribute an additional configurable delivery load.

The directional mixing energy is:

```text
E(f,r) = (f+r) log(f+r) - f log(f) - r log(r)
```

For a candidate route step, the scheduler charges only the positive
incremental entropy:

```text
delta = max(0, E(after adding candidate) - E(before))
penalty += entropy_weight * bottleneck_price * delta / edge_capacity
```

This is zero for a purely one-way stream and rises when the assignment creates
or strengthens counterflow. It is smoother than the former linear opposing
load and automatically has diminishing sensitivity as one direction becomes
dominant.

Relevant opt-in environment flags:

```text
LORR_DIRECTIONAL_ENTROPY=on
LORR_ENTROPY_WEIGHT=4
LORR_PORTAL_DELIVERY=on
LORR_PORTAL_DELIVERY_GAIN=1
LORR_DIRECTIONAL_AGE_SCALE=100
LORR_TOPOLOGY_TILE=8
```

`LORR_TOPOLOGY_MAX_TILES` was also added so finer topology experiments do not
silently return an empty graph. Tile size 4 built successfully with 4096 nodes
and about 190 ms preprocessing, but did not improve throughput.

## Feature comparison

All quoted runs used normal action timing, heap scheduler, pool 64, pickup
weight 2, congestion gamma 0, parallel candidate build, and no fast mode.

Normal-speed `simulationTime=1000`, repeat 3:

| Feature | Runs | Mean | Range |
|---|---:|---:|---:|
| Linear directional | 418 / 426 / 427 | 423.67 | 9 |
| Entropy only, weight 1 | 424 / 418 / 418 | 420.00 | 6 |
| Entropy + delivery, weight 4/gain 1 | 426 / 429 / 423 | **426.00** | 6 |
| Entropy + delivery, weight 5/gain 1 | 423 / 424 / 421 | 422.67 | 3 |
| Entropy + delivery, weight 4/gain 0.5 | 423 / 426 / 421 | 423.33 | 5 |

Normal-speed `simulationTime=2000`, repeat 3:

| Feature | Runs | Mean |
|---|---:|---:|
| No-repair baseline | 970 / 968 / 957 | 965.00 |
| Linear directional | 967 / 977 / 966 | 970.00 |
| Entropy + delivery, weight 4/gain 1 | 985 / 978 / 976 | **979.67** |

The entropy+delivery feature improved mean throughput by 9.67 tasks (+1.0%)
over the fresh linear result and 14.67 tasks (+1.52%) over the no-repair
baseline. Median was 978 and range was 9. Scheduler mean was 5.45 ms and max
was 20.08 ms against a 490 ms budget. There were no planner errors, schedule
errors, or entry timeouts.

## Rejected or non-promoted experiments

- Static delivery weight 1.25 looked good at horizon 600 but fell to mean
  954.33 at horizon 2000.
- Dynamic delivery completion pressure, coarse traffic-light phases, task
  aging, and admission control all reduced short-horizon Boston throughput.
- Unmatched 1-opt repair made zero moves under Boston's one-new-task-per-free-
  agent workload.
- Fine 4x4 topology increased preprocessing and did not beat tile 8.
- Entropy without delivery awareness was worse than the linear feature.
- Entropy weight 5 and delivery gain 0.5 did not reproduce their single-run
  normal-600 advantage in repeat-3 normal-1000 validation.

## Recommended benchmark configuration

```text
--scheduler heap
--heap-pool 64
--heap-warm-ms 5
--parallel on
--congestion on
--congestion-gamma 0
--pickup-weight 2
--delivery-weight 1
--topology off
--topology-tile 8
--directional-repair on
--directional-age-scale 100
--directional-entropy on
--entropy-weight 4
--portal-delivery on
--portal-delivery-gain 1
--local-repair-ms 10
--local-repair-attempts 5000
--local-repair-max-pct 0
```

The feature remains opt-in so it cannot silently affect untested domains.
The next promising city-only experiment is time-windowed portal entropy: only
count opposing routes whose estimated arrival windows at a portal overlap.

# Phase 0 Results

Status: complete.

## Summary

Phase 0 reproduced the second-strategy Phase 5 code base on the new
`fourth_strategy` branch with no scheduler code changes.

Hard-fail fields stayed clean in every run:

- `numScheduleErrors == 0`
- `numPlannerErrors == 0`
- `numEntryTimeouts == 0`

The key finding is that this benchmark is materially wall-clock sensitive.
Historical-style acceptance commands, without trend output and without `-d 3`,
produced a primary total of `2564`, close enough to use as the fourth-strategy
local baseline but below the historical `2604`. A trend-output stress pass
produced `2533`; `fulfill_1000` dropped from `505` acceptance to `470` stress.

Therefore Phase 1/2 comparisons must use the same acceptance protocol and should
not treat trend-output runs as performance acceptance. Trend output remains
useful only for diagnosis.

## Acceptance Results

Acceptance command shape:

```bash
./build/lifelong -i <input> -o <output> -s <horizon> -c 3
```

Communication guards add `-t 250`. Runs were sequential.

| Case | Historical Second Phase 5 | Phase 0 | Delta | Schedule Errors | Planner Errors | Entry Timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze_1000 | 101 | 95 | -6 | 0 | 0 | 0 |
| room_1000 | 177 | 185 | +8 | 0 | 0 | 0 |
| random_1000 | 729 | 732 | +3 | 0 | 0 | 0 |
| bos_1000 | 360 | 360 | 0 | 0 | 0 | 0 |
| fulfill_1000 | 551 | 505 | -46 | 0 | 0 | 0 |
| orz_1000 | 368 | 366 | -2 | 0 | 0 | 0 |
| iron_1000 | 318 | 321 | +3 | 0 | 0 | 0 |
| Primary total | 2604 | 2564 | -40 | 0 | 0 | 0 |
| maze_1000_t250 | 92 | 98 | +6 | 0 | 0 | 0 |
| iron_500_t250 | 94 | 93 | -1 | 0 | 0 | 0 |

## Stress/Trend Results

These runs used the initial third-style command shape:

```bash
./build/lifelong -i <input> -o <output> -s <horizon> -c 3 -d 3 \
  --taskTrendFile <trend> --taskTrendInterval 100
```

They are recorded as wall-clock sensitivity evidence, not acceptance.

| Case | Acceptance | Stress/Trend | Delta | Schedule Errors | Planner Errors | Entry Timeouts |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| maze_1000 | 95 | 96 | +1 | 0 | 0 | 0 |
| room_1000 | 185 | 182 | -3 | 0 | 0 | 0 |
| random_1000 | 732 | 719 | -13 | 0 | 0 | 0 |
| bos_1000 | 360 | 368 | +8 | 0 | 0 | 0 |
| fulfill_1000 | 505 | 470 | -35 | 0 | 0 | 0 |
| orz_1000 | 366 | 359 | -7 | 0 | 0 | 0 |
| iron_1000 | 321 | 339 | +18 | 0 | 0 | 0 |
| Primary total | 2564 | 2533 | -31 | 0 | 0 | 0 |
| maze_1000_t250 | 98 | 98 | 0 | 0 | 0 | 0 |
| iron_500_t250 | 93 | 91 | -2 | 0 | 0 | 0 |

## Repeated Fulfill Check

`fulfill_1000` is the most sensitive Phase 0 case.

| Run | Options | Tasks | Notes |
| --- | --- | ---: | --- |
| historical Phase 5 | `-s 1000 -c 3` | 551 | recorded in second strategy docs |
| Phase 0 single check | `-s 1000 -c 3` | 544 | close historical reproduction |
| Phase 0 acceptance matrix | `-s 1000 -c 3` | 505 | same command shape, later sequential run |
| Phase 0 stress/trend | `-s 1000 -c 3 -d 3 --taskTrendFile ...` | 470 | diagnostic only |

## Decision

Proceed to Phase 1/2, but change the fourth-strategy validation rules:

- Use acceptance commands without trend output for keep/revert decisions.
- Use trend/diagnostic runs only after acceptance to explain behavior.
- Compare Phase 2 against the reproduced acceptance baseline in the same
  branch/session, not against historical `2604` as a hard threshold.
- Treat `fulfill_1000 >= 600` as a strong-success target, not a required Phase 2
  keep condition. A smaller `fulfill` improvement can justify continuing if
  primary total and guard maps remain stable.

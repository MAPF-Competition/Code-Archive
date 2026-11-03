# First Strategy

## Context

LoRR 2026 Task Scheduling Track에서는 scheduler만 수정하고 default planner/executor는 그대로 사용한다. Scheduler의 유일한 공식 출력은 `proposed_schedule[agent_id] = task_id`이며, 이후 default traffic-flow + PIBT planner와 default executor가 실제 이동을 처리한다.

현재 start-kit 3.1.0의 기본 scheduler는 단순 distance-based greedy이다.

- 새로 free가 된 agent와 새로 reveal된 task를 내부 set에 누적한다.
- 각 free agent마다 모든 free task를 훑는다.
- 현재 agent 위치에서 task의 ordered errand locations를 모두 방문하는 heuristic distance 합이 가장 작은 task를 즉시 배정한다.
- 전역 matching, congestion, stochastic delay, rotation/counter cost, planner traffic 상태는 직접 고려하지 않는다.

핵심 개선 방향은 "가까운 task 배정" 자체가 아니라 "default planner/executor가 hidden instance에서도 덜 막히게 하는 task 배정"이다.

## Generalization First

공개 start-kit 예제는 training set이 아니라 smoke/regression set으로 취급한다. 대회 평가는 hidden/main/test instances와 live leaderboard 중심이고, 공개 예제 4개 점수에 맞춘 튜닝은 제출 성능을 악화시킬 수 있다.

따라서 전략의 우선순위는 다음과 같다.

1. 규칙 안전성: invalid schedule, timeout, default component state 조작을 만들지 않는다.
2. 구조적 일반성: map 이름이나 공개 instance id가 아니라 runtime에서 계산 가능한 feature만 사용한다.
3. Worst-case regression 관리: total score 개선보다 domain 간 일관성과 최악 regression을 더 중요하게 본다.
4. 낮은 계산 비용: scheduler가 planner 시간을 잠식하지 않도록 C++에서 bounded work만 수행한다.

금지할 것:

- `maze`, `room`, `random`, `bos` 같은 공개 domain 이름을 직접 분기 조건으로 쓰기.
- 공개 예제 4개의 total score만 보고 parameter를 고정하기.
- 특정 공개 task distribution에 맞춘 threshold tuning.
- scheduler track에서 허용되지 않는 방식으로 `SharedEnvironment`, `task_pool`, task/state data를 조작하기.

허용할 것:

- `env->num_of_agents`, 현재 free agent 수, free task 수, task backlog 같은 규모 feature.
- map의 traversable ratio, local obstacle density, region occupancy 같은 구조적 feature.
- 현재 delayed agents, observed wait/congestion 같은 runtime 관측 feature.
- 모든 경우에 valid partial schedule을 반환하는 timeout-safe logic.

## Phase 1 Evidence

Phase 1은 scoring strategy가 아니라 rule-safe guardrail base이다.

최종 Phase 1 결과:

| problem | baseline | phase 1 | delta |
|---|---:|---:|---:|
| maze-example_40 | 98 | 93 | -5 |
| room-example_150 | 162 | 152 | -10 |
| random-example_400 | 657 | 689 | +32 |
| bos-example_600 | 308 | 312 | +4 |
| total | 1225 | 1246 | +21 |

해석:

- Safety counters는 모두 0이라 guardrail은 유효하다.
- Small-domain regression이 있으므로 Phase 1 자체를 최종 후보로 보기는 어렵다.
- Assignment order 변경은 단순 refactor가 아니라 algorithmic change이다.
- `proposed_schedule`을 `env->curr_task_schedule`로 덮어쓰는 계획은 폐기한다. planning 중 task completion으로 `proposed_schedule`이 변할 수 있어서 stale assignment를 되살릴 위험이 있다.

## Recommended Direction

### 1. Conservative Structural Scheduler

다음 코드 변경은 heap/global matching이 아니라 conservative structural improvement부터 시작한다.

- Phase 1 guardrail을 유지한다.
- 기본 nearest-task greedy의 assignment order를 가능한 한 보존한다.
- 공개 map 이름이 아니라 runtime feature로만 fallback/threshold를 결정한다.
- 작은 instance에서는 baseline에 가까운 local greedy를 유지한다.
- 큰 instance에서는 계산량을 제한하면서 congestion-aware cost를 점진적으로 더한다.

이 단계의 목적은 공개 예제 점수 극대화가 아니라 hidden instance에서 망가지기 어려운 scheduler surface를 만드는 것이다.

### 2. Congestion-Aware Cost

cost function은 다음처럼 단순하고 구조적인 feature로 시작한다.

```text
cost(agent, task)
  = distance(agent, task_remaining_path)
  + alpha * region_occupancy(first_goal_region)
  + beta * obstacle_density(first_goal_region)
  + gamma * observed_delay_or_wait_risk(agent, region)
```

실전적으로는 Verstand 2024 2위 리포트의 CATS/TSDTATD 계열처럼 coarse region density를 쓰는 방향이 적합하다.

- map을 fixed-size 또는 map-size-relative square regions로 분할한다.
- task의 next goal 또는 first unopened goal이 속한 region을 찾는다.
- region 안의 agent count, traversable cell count, obstacle density를 센다.
- crowded/narrow region으로 새 task가 과도하게 몰리면 비용을 올린다.

중요한 제한:

- region size와 weight는 공개 예제 점수에 직접 맞추지 않는다.
- 값은 agent count, map area, traversable ratio 같은 scale-normalized feature에서 유도한다.
- 한 domain에서만 이득인 penalty는 기본적으로 reject한다.

### 3. Sparse Global Assignment as Later Branch

Heap-based sparse global greedy는 여전히 유력하지만 Phase 2가 아니라 이후 branch로 둔다.

기본 형태:

- 각 free agent에 대해 top-K candidate tasks만 만든다.
- candidate cost는 distance + structural congestion cost로 계산한다.
- 모든 candidate를 global heap에 넣고 가장 좋은 valid agent-task pair부터 배정한다.
- 이미 배정된 task나 agent는 skip한다.
- 시간이 부족하면 현재까지의 valid schedule을 반환한다.

No-Man-Sky 2024 우승 리포트도 Hungarian 같은 복잡한 전역 최적화보다 heap 기반 greedy가 실전에서 더 효과적이었다고 보고했다. 하지만 Phase 1에서 ordering sensitivity가 확인되었으므로, heap/global ordering은 별도 phase에서 명시적으로 검증해야 한다.

### 4. Delay-Aware Robust Scheduling

2026 start-kit에는 stochastic delay가 추가되어 있다.

- `env->delay_event_distribution`: `bernoulli` 또는 `poisson`
- `env->delay_time_distribution`: `uniform` 또는 `gaussian`
- 각 `State`에는 `delay.inDelay`, `delay.minDelay`, `delay.maxDelay`가 있다.

numeric `pDelay`는 runtime environment에 직접 노출되지 않지만, 현재 delay 상태와 과거 wait/congestion은 관측할 수 있다.

초기 구현에서는 다음 정도가 현실적이다.

- 현재 `delay.inDelay == true`인 agent는 새 task 배정 우선순위를 낮춘다.
- 최근 wait가 많이 발생한 region은 task 비용을 올린다.
- 좁은 통로와 high-density region의 task를 너무 많은 agent에게 몰아주지 않는다.
- long-delay domain에서는 active task 수를 보수적으로 유지해 congestion cascade를 줄인다.

AAAI 2025의 delay probability LMAPF 연구는 지연 대응 전략이 throughput을 크게 바꿀 수 있음을 보여준다. Scheduler track에서는 직접 executor를 바꿀 수 없으므로, delay를 유발하기 쉬운 assignment를 피하는 쪽으로 반영한다.

### 5. Flow-Based Assignment as Advanced Branch

가장 관련도 높은 최신 연구는 AAMAS 2026 accepted paper인 "Flow-Based Task Assignment for Large-Scale Online Multi-Agent Pickup and Delivery"이다.

핵심 아이디어:

- agent-task complete bipartite graph를 만들지 않는다.
- map graph 자체를 min-cost flow network로 사용한다.
- available agents에서 available tasks까지 flow를 흘린다.
- assignment와 guide path를 동시에 얻는다.
- congestion-aware edge cost를 넣을 수 있다.

논문은 20k agents, 30k tasks를 1초 planning time 안에서 처리할 수 있다고 주장한다. 이 대회 task scheduling track에 가장 직접적으로 맞는 방향이지만, 구현 난도가 높으므로 main branch의 안정 baseline과 분리해서 실험한다.

## Revised Roadmap

### Phase 1: Safe Guardrail Base

완료.

- scheduler-track 파일만 수정한다.
- opened task와 current/proposed reserved tasks를 보존한다.
- stale free agent/task를 제거한다.
- timeout 시 valid partial schedule을 반환한다.
- 이 결과는 safety base이지 최종 scoring strategy가 아니다.

### Phase 2: Strategy and Anti-Overfit Protocol

현재 단계.

- `first_strategy.md`를 generalization-first 원칙에 맞게 수정한다.
- 공개 예제는 smoke/regression set으로만 정의한다.
- hidden instance에 일반화되지 않는 measurement-only trial은 폐기한다.
- 다음 코드 변경의 acceptance rule을 worst-case regression 중심으로 정한다.

### Phase 3: Conservative Structural Improvement

- Phase 1 guardrail을 유지한다.
- assignment order 변화는 최소화한다.
- map/domain 이름이 아닌 규모와 density feature로 fallback을 결정한다.
- distance cost에 작은 congestion term을 추가하되, scale-normalized weight만 사용한다.
- 공개 예제에서는 error 0과 worst-case regression을 먼저 본다.

### Phase 4: Sparse Global Greedy

- Phase 3가 안정적이면 top-K/global heap을 별도 commit으로 실험한다.
- K는 공개 점수가 아니라 free task 수와 time budget에 따라 bounded value로 정한다.
- small/low-contention 상황에서는 Phase 3 fallback을 유지한다.

### Phase 5: Delay/Wait Heatmap and Flow Branch

- observed delay/wait를 region별 exponential decay로 유지한다.
- delay-heavy region으로 task가 몰리는 것을 줄인다.
- flow-based assignment는 고난도 branch로 분리해 검증한다.

## Validation Policy

공개 benchmark 사용 목적:

- build 확인
- schedule/planner/timeout error 확인
- gross regression 확인
- 여러 domain에서 directionally consistent한지 확인

공개 benchmark 사용 금지 목적:

- 특정 숫자에 맞춘 parameter tuning
- 특정 map/domain 이름 조건 분기
- 4개 예제 total score만 보고 알고리즘 채택
- small case regression을 large case gain으로 덮고 넘어가기

채택 기준:

- 모든 공개 예제에서 `numScheduleErrors == 0`
- 모든 공개 예제에서 `numPlannerErrors == 0`
- 모든 공개 예제에서 `numEntryTimeouts == 0`
- 최소 3개 이상 domain에서 meaningful regression 없음
- worst-case regression이 Phase 1보다 커지면 reject 또는 modify
- 알고리즘 설명이 hidden instance에도 적용 가능한 구조적 이유를 가져야 함

## Source Priorities

좋은 학회/저널 기준으로는 다음 라인을 우선 추적한다.

- AAMAS: multi-agent task assignment, MAPD, TAPF
- AAAI/IJCAI: scalable MAPF, traffic flow, guidance graph, PIBT variants
- ICAPS/SOCS: planning/search 기반 MAPF와 scheduling
- ICRA/IROS/RA-L: robot warehouse, pickup-and-delivery, practical multi-robot systems
- AIJ/JAIR: 검증된 MAPF/MAPD 알고리즘과 이론

가장 바로 참고할 최신 연구/자료:

- Flow-Based Task Assignment for Large-Scale Online Multi-Agent Pickup and Delivery, AAMAS 2026
- Online Guidance Graph Optimization for Lifelong Multi-Agent Path Finding, AAAI 2025
- Guidance Graph Optimization for Lifelong Multi-Agent Path Finding, IJCAI 2024
- Traffic Flow Optimisation for Lifelong Multi-Agent Path Finding, AAAI 2024
- Adaptive Congestion-Based Algorithms for Multi-Goal Task Assignment and Path Finding, LoRR Expo 2025
- Enhancing PIBT via Multi-Action Operations, LoRR Expo 2025
- Concurrent Planning and Execution in Lifelong MAPF with Delay Probabilities, AAAI 2025

## Bottom Line

첫 전략은 다음 한 문장으로 갱신한다.

> Phase 1 guardrail을 safety base로 유지하고, 공개 예제에 과적합하지 않는 구조적 feature 기반 scheduler로 발전시킨다. 먼저 conservative congestion-aware improvement를 적용하고, sparse global greedy와 flow-based assignment는 ordering sensitivity와 hidden generalization 위험을 통제할 수 있을 때 별도 phase로 실험한다.

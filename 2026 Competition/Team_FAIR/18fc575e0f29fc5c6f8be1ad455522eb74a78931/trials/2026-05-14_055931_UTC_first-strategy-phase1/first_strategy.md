# First Strategy

## Context

LoRR 2026 Task Scheduling Track에서는 scheduler만 수정하고 default planner/executor는 그대로 사용한다. 따라서 scheduler의 출력인 `proposed_schedule[agent_id] = task_id`가 각 agent의 다음 goal을 결정하고, 이후 default traffic-flow + PIBT planner가 그 목표를 향해 경로를 만든다.

현재 start-kit 3.1.0의 기본 scheduler는 단순 distance-based greedy이다.

- 새로 free가 된 agent와 새로 reveal된 task를 내부 set에 누적한다.
- 각 free agent마다 모든 free task를 훑는다.
- 현재 agent 위치에서 task의 ordered errand locations를 모두 방문하는 heuristic distance 합이 가장 작은 task를 즉시 배정한다.
- 전역 matching, congestion, stochastic delay, rotation/counter cost, planner traffic 상태는 직접 고려하지 않는다.

따라서 핵심 개선 방향은 "가까운 task 배정"이 아니라 "default planner가 덜 막히게 하는 task 배정"이다.

## Recommended Direction

### 1. C++ Sparse Global Assignment Baseline

첫 구현은 Python이 아니라 C++ `src/TaskScheduler.cpp`에서 진행하는 것이 좋다. 10k agents 규모에서는 Python scheduler가 병목이 될 가능성이 높다.

기본 형태:

- 각 free agent에 대해 top-K candidate tasks만 만든다.
- candidate cost는 distance 기반으로 빠르게 계산한다.
- 모든 candidate를 global heap에 넣고 가장 좋은 agent-task pair부터 배정한다.
- 이미 배정된 task나 agent는 skip한다.
- 시간이 부족하면 현재까지의 valid schedule을 반환한다.

No-Man-Sky 2024 우승 리포트도 Hungarian 같은 복잡한 전역 최적화보다 heap 기반 greedy가 실전에서 더 효과적이었다고 보고했다. 이유는 actual planner cost 추정이 불완전하고, scheduler 시간이 planner 시간을 잠식하기 때문이다.

### 2. Congestion-Aware Cost

cost function은 다음 형태로 시작한다.

```text
cost(agent, task)
  = dist(agent, first_goal)
  + remaining_task_distance(task)
  + alpha * congestion(first_goal_region)
  + beta * obstacle_density(first_goal_region)
  + gamma * delay_or_wait_risk(agent, region)
```

특히 large warehouse, sortation, game map에서는 congestion term이 중요하다.

실전적으로는 Verstand 2024 2위 리포트의 CATS/TSDTATD 계열이 적합하다.

- map을 fixed square region으로 분할한다. 예: 12x12 또는 16x16.
- task의 first goal이 속한 region을 찾는다.
- 그 region 안의 agent 수와 traversable cell 수를 센다.
- density가 높은 region의 task는 비용을 올린다.
- obstacle이 많아 실제 통로가 좁은 region은 더 큰 penalty를 준다.

이 방식은 pairwise path simulation 없이도 heavy traffic을 반영할 수 있고, 대규모 instance에서 계산량이 작다.

### 3. Delay-Aware Robust Scheduling

2026 start-kit에는 stochastic delay가 추가되어 있다.

- `env->delay_event_distribution`: `bernoulli` 또는 `poisson`
- `env->delay_time_distribution`: `uniform` 또는 `gaussian`
- 각 `State`에는 `delay.inDelay`, `delay.minDelay`, `delay.maxDelay`가 있다.

numeric `pDelay`는 runtime environment에 직접 노출되지 않지만, 현재 delay 상태와 과거 wait/congestion은 관측할 수 있다.

초기 구현에서는 다음 정도가 현실적이다.

- 현재 `delay.inDelay == true`인 agent는 새 task 배정 우선순위를 낮춘다.
- 최근 wait가 많이 발생한 region은 task 비용을 올린다.
- 좁은 통로와 high-density region의 task를 너무 많은 agent에게 몰아주지 않는다.
- long-delay domain에서는 active task 수를 줄여 congestion cascade를 완화한다.

AAAI 2025의 delay probability LMAPF 연구는 지연 대응 전략이 throughput을 크게 바꿀 수 있음을 보여준다. Scheduler track에서는 직접 executor를 바꿀 수 없으므로, delay를 유발하기 쉬운 assignment를 피하는 쪽으로 반영한다.

### 4. Flow-Based Assignment as Advanced Branch

가장 관련도 높은 최신 연구는 AAMAS 2026 accepted paper인 "Flow-Based Task Assignment for Large-Scale Online Multi-Agent Pickup and Delivery"이다.

핵심 아이디어:

- agent-task complete bipartite graph를 만들지 않는다.
- map graph 자체를 min-cost flow network로 사용한다.
- available agents에서 available tasks까지 flow를 흘린다.
- assignment와 guide path를 동시에 얻는다.
- congestion-aware edge cost를 넣을 수 있다.

논문은 20k agents, 30k tasks를 1초 planning time 안에서 처리할 수 있다고 주장한다. 이 대회 task scheduling track에 가장 직접적으로 맞는 방향이지만, 구현 난도가 높다.

따라서 권장 순서는 다음과 같다.

1. congestion-aware heap greedy를 안정 baseline으로 만든다.
2. local benchmark에서 충분히 개선되는지 확인한다.
3. 별도 branch에서 flow-based assignment를 실험한다.
4. flow branch가 안정적이면 본선용으로 교체한다.

### 5. Offline Map-Specific Tuning

Track 규칙상 scheduler는 valid schedule만 반환해야 하고, shared environment나 task data를 조작하면 안 된다. 하지만 map별 parameter tuning은 가능하다.

튜닝 대상:

- candidate top-K
- region square size
- `alpha`, `beta`, `gamma`
- small/medium/large map별 matching strategy
- active-agent cap
- task reassignment 허용 범위: `idx_next_loc == 0`인 task만

Guidance Graph Optimization 계열 연구(IJCAI 2024 GGO, AAAI 2025 Online GGO, 2026 MGGO)는 traffic guidance가 lifelong MAPF throughput에 중요하다는 근거를 제공한다. Scheduler track에서는 planner guidance graph를 직접 바꾸기 어렵지만, task가 어느 region으로 배정되는지 조절해서 유사한 효과를 노릴 수 있다.

## Implementation Roadmap

### Phase 1: Safe Baseline

- `proposed_schedule = env->curr_task_schedule`로 시작한다.
- open task를 가진 agent는 절대 바꾸지 않는다.
- free agent와 아직 open되지 않은 task만 대상으로 한다.
- 기존 default greedy보다 deterministic하게 agent/task 순서를 관리한다.
- timeout check를 촘촘히 넣고, 항상 valid partial schedule을 반환한다.

### Phase 2: Heap-Based Global Greedy

- free task별 first goal, remaining task distance를 precompute한다.
- free agent별 top-K candidate를 만든다.
- candidate를 heap에 넣어 global best pair부터 배정한다.
- 같은 task 중복 배정을 방지한다.
- large instance에서는 top-K를 작게 유지한다.

### Phase 3: Congestion Penalty

- map을 square regions로 나눈다.
- 각 planning call마다 region별 agent count를 계산한다.
- task first goal region의 density를 cost에 넣는다.
- obstacle density와 traversable cell count도 반영한다.
- domain별로 penalty weight를 튜닝한다.

### Phase 4: Delay/Wait Heatmap

- 현재 delayed agents 수를 region별로 집계한다.
- staged action이나 observed state 변화에서 wait-heavy region을 추정한다.
- exponential decay로 최근 congestion을 유지한다.
- delay-heavy region에 새 task 배정을 과도하게 몰지 않는다.

### Phase 5: Flow-Based Experimental Branch

- map graph adjacency를 만든다.
- available agent source와 task sink를 구성한다.
- min-cost max-flow 또는 successive shortest augmenting path를 구현한다.
- unit edge cost에서 시작해 congestion-aware edge cost로 확장한다.
- extracted flow path를 assignment만으로 사용해도 되고, 이후 planner warm-start까지 고려한다.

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

첫 전략은 다음 한 문장으로 정리된다.

> C++에서 heap-based sparse global greedy scheduler를 만들고, task first-goal region의 congestion/density/delay risk를 비용에 넣어 default traffic-flow + PIBT planner가 막히지 않게 배정한다. 이후 flow-based assignment를 고난도 branch로 실험한다.

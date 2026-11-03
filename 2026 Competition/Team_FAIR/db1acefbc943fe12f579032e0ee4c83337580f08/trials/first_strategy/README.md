# First Strategy Trial History

## Summary

이 디렉토리는 `first_startegy` 브랜치에서 수행한 first strategy 계열 trial 기록을 모아둔다.

현재 결론:

- 현재 제출 후보는 Phase 3e schedule-sanitize hotfix이다.
- `src/TaskScheduler.cpp`는 Phase 3d nearest-task greedy 위에 Phase 3e 출력 schedule 정규화만 추가한 상태로 유지한다.
- first strategy의 저위험 incremental improvement 라인은 Phase 3d에서 사실상 수렴했다.
- Phase 3e는 scoring heuristic 추가가 아니라 hidden Maze 계열 invalid schedule warning 방지용 safety patch다.
- 이후 큰 구조 변경은 second strategy로 분리하는 것이 맞다.

## Candidate

Phase 3e가 현재 후보인 이유:

- Phase 1 guardrail을 유지한다.
- stale agent/task, opened task, duplicate assignment 같은 schedule safety 위험을 줄인다.
- congestion, delay, global ordering 같은 추가 heuristic을 제거해 hidden instance 일반화 리스크를 낮춘다.
- Phase 3d nearest-task greedy scoring을 유지하면서, 반환 직전 schedule vector만 validator 기준으로 sanitize한다.
- Phase 3d가 first-strategy scoring baseline이고, Phase 3e는 safety counter clean 상태를 우선하는 제출용 hotfix다.

Recorded Phase 3d score:

| Case | Score | Safety |
| --- | ---: | --- |
| maze-example_40 | 98 | clean |
| room-example_150 | 155 | clean |
| random-example_400 | 687 | clean |
| bos-example_600 | 315 | clean |
| total | 1255 | clean |

## Phase Timeline

| Phase | Directory | Decision | Main Lesson |
| --- | --- | --- | --- |
| Phase 1 | `2026-05-14_055931_UTC_first-strategy-phase1` | safety base | Guardrail scheduler is valid, but not enough as a final scoring story. |
| Phase 2 | `2026-05-14_115147_UTC_first-strategy-phase2-strategy-revision` | strategy update | Public examples must be smoke/regression checks, not tuning targets. |
| Phase 3 | `2026-05-14_120143_UTC_first-strategy-phase3-conservative-congestion` | modify | Coarse congestion penalty was safe but hurt large active cases. |
| Phase 3b | `2026-05-14_121703_UTC_first-strategy-phase3b-selective-congestion` | modify | Local-agent-aware congestion helped random but hurt city/total. |
| Phase 3c | `2026-05-14_122929_UTC_first-strategy-phase3c-strict-overload` | modify | Strict overload was the best congestion variant, but still not enough. |
| Phase 3d | `2026-05-14_124436_UTC_first-strategy-phase3d-restore-guardrail-candidate` | keep | Removing mixed heuristics produced the best current candidate. |
| Phase 3e | `2026-05-15_065514_UTC_first-strategy-phase3e-schedule-sanitize-hotfix` | keep | Sanitizing the outgoing schedule blocks stale/duplicate invalid assignments without changing Phase 3d greedy scoring. |
| Phase 4a | `2026-05-14_125259_UTC_first-strategy-phase4a-delay-aware-deferral` | modify | Simple delayed-agent deferral was too blunt and hurt city. |
| Phase 4b | `2026-05-14_130705_UTC_first-strategy-phase4b-bounded-sparse-global-greedy` | modify | Sparse global top-K assignment disrupted city/bos too much. |
| Phase 5a | `2026-05-14_132656_UTC_first-strategy-phase5a-small-baseline-fallback` | rollback | Calling the default scheduler directly is unsafe due to hidden persistent state. |

## Journey

The first strategy started from a conservative premise: preserve the start-kit scheduler's nearest-task behavior where possible, but make it safer and slightly more structure-aware.

Phase 1 established the useful part of that idea. The scheduler became safer by filtering invalid agents, stale tasks, opened tasks, and duplicate reservations. This produced a usable base.

Phase 2 reframed the work around anti-overfit validation. The public examples were treated as smoke/regression coverage rather than a training set.

Phase 3 through Phase 3c explored congestion-aware cost. The variants were safe, and some individual cases improved, especially random. However, the signal was inconsistent. Congestion penalties that helped one layout tended to hurt another, especially city-like layouts.

Phase 3d restored the guardrail-only scheduler. This became the current candidate because it removed the unstable heuristic layer and produced the best recorded total.

Phase 3e kept Phase 3d's greedy assignment order but added an explicit outgoing schedule sanitization pass. This was a safety hotfix for hidden Maze-style invalid schedule warnings, not a scoring strategy change.

Phase 4a tested simple delay awareness. It was safe, but delaying assignment for currently delayed agents was too blunt. The city regression outweighed small gains elsewhere.

Phase 4b tested bounded sparse global greedy. It reduced some local ordering dependence, but the global top-K assignment damaged city/bos significantly. This showed that global ordering is not automatically safer than local greedy in this scheduler/planner stack.

Phase 5a tested a small/medium fallback to the default scheduler. This failed the safety rule. The default scheduler has persistent internal free-task state that `TaskScheduler.cpp` cannot sanitize directly, so completed task ids could be proposed again.

## What First Strategy Proved

- Guardrails are worthwhile.
- Public benchmark total alone is not a reliable design guide.
- Small heuristic layers can create domain-specific regressions.
- Direct reuse of default scheduler internals is unsafe unless its state can be controlled.
- Phase 3d is the strongest recorded scoring baseline in this line.
- Phase 3e is the safer submission form because it preserves Phase 3d behavior while sanitizing stale outgoing assignments.

## Limit

First strategy is now close to its natural limit.

The original plan was to add low-risk improvements on top of nearest-task greedy. The experiments show that this path has limited headroom:

- congestion cost was not robust enough
- simple delay deferral was not robust enough
- sparse global greedy changed ordering too aggressively
- direct baseline fallback was unsafe

Further gains probably require a second strategy with a larger structural change, such as native assignment-order redesign, wait/delay heatmaps, or a flow-inspired assignment branch.

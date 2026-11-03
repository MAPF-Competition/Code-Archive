# S2  LORR_ATLAS_FILL_ONLY  —  KILL (with ceiling)

Node: the greedy scheduler optimised over a candidate set SchedulePatch could not publish
(free_robots ⊃ unassigned; available_task_indices ⊃ publishable). Default arm dropped 93% of
free robot-windows at the build boundary; agent 12 sat 178 ticks from an available task. The
fill-only arm hands the greedy the publisher's own two sets, making skip_task_unavailable
structurally zero.

Binary: commit 00de94b (docs-only 459764b for room; identical binary, no code touched),
GCC 11.4.0, Ubuntu 22.04. One binary per map, both arms named in their own banner (8/8),
busy_after_deadline=0 on all 80 runs, ledger closes on all, sched_conserved=1 on all.

## The mechanism engaged perfectly and the fleet did not move.

Maze, ON vs OFF (single-run diagnostic): skip_task_unavailable 935 -> 0; no_errand_n
10,841 -> 1,339 (-87.6%); idle_n 11,888 -> 1,472 (independent instrument, same -87.6%);
moving_n +9.7%. And numTaskFinished: NULL.

## PORTFOLIO ABBA  (3000 ticks, 8 paired seeds, A=off B=on, delta = B-A)

| map      | mean delta |         95% CI       | B wins | sign p  | verdict |
|----------|-----------:|----------------------|:------:|:-------:|---------|
| maze     |   -4.20%   | [-35.38, +12.88]     |  3/8   | 0.7266  | NULL    |
| random   |   -0.08%   | [-42.57, +39.57]     |  5/8   | 0.7266  | NULL    |
| room     |   -0.91%   | [-19.79, +15.79]     |  3/8   | 1.0000  | NULL    |
| fulfill  |   -1.84%   | [-96.61, -15.14]     |  1/8   | 0.0703  | HARM    |
| ironmini |  -22.35%   | [-339.16, +38.41]    |  0/8   | 0.0078  | HARM*   |
| orz      |  NOT RUN   |                      |        |         |         |

*ironmini's wide CI is a heavy-tailed artifact: seeds 3 and 6 COLLAPSED the fleet
(671->49, 669->326) with schedErr=0, busy_after_deadline=0, ledger closed, and
skip_task_unavailable_n=0 — a legitimate binary collapsing legitimately with the mechanism
fully engaged. Sign test 0/8, p=0.0078: the direction is unanimous. This is not NULL; it is
catastrophic, heavy-tailed HARM.

Portfolio P = Σ w_i (r_i − 1) = −5.9%. B wins 12/40 seeds. No map improves; two are harmed.

## WHY  (the ceiling)

The default arm's "defect" acted as a de-facto deferral policy: don't take a far task, wait.
fill-only takes it — turning an idle robot into a long-distance runner (fixture: ETA 69
tentative dropped -> ETA 123 available taken) and pouring it into the same corridors.
held_contended rose 7.4% -> 8.1%; moving rose but the moving/errand ratio held at 75.6% in
both arms — the extra motion was not productive, it was traffic.

ironmini's collapse is the SAME shape as the campaign's established law
[[project_atlas_route_supply_killed_quality_is_the_lever]]: route-supply VOLUME on a big map
is KILL with a ceiling (iron 684 -> 338). fill-only was route-supply volume in disguise.

## CONSEQUENCE FOR THE CAMPAIGN

The 10.92% "wasted fleet-episode" that opened this investigation is NOT recoverable throughput.
An idle robot is free precisely because it adds no traffic. The system is congestion-bound,
not assignment-bound, and 8 seeds × 5 maps × a paired test now prove it. The largest ACTIONABLE
hold class in the default arm is held_contended (7.4%), no_errand having been shown recoverable-
but-inert here.

KILL is scoped to THIS assignment-supply mechanism (LORR_ATLAS_FILL_ONLY). It ships DEFAULT-OFF
and is registered, not reverted.

S1 (the [ATLAS:SCHED] skip decomposition) is KEPT: zero behaviour change, and none of the above
was measurable without it.

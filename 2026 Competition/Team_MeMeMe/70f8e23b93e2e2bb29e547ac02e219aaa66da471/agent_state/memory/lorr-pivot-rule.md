---
name: lorr-pivot-rule
description: "Stopping rule for RUN 8 Scheduling loop — pivot to Combined track early if 2 more cycles come up empty (user, 12 Jul, overrides the ≥15 floor)"
metadata: 
  node_type: memory
  type: feedback
  originSessionId: 47d8e9f0-654b-42d5-a82f-555261e2a749
---

User (12 Jul, mid RUN 8): "如果再有两轮 没啥希望 我们就跳下个阶段吧" — if the next TWO cycles show no promise, jump to the next phase.

**Why:** After 4 cycles the scheduler is near its on-box ceiling — RESWAP (C89, +1332/+9.1%) is the one structural win; CHAIN/FINADMIT/ENDV all rejected, and research keeps rating the remaining queue low-EV. The user is willing to pivot early rather than grind the full ≥15-Scheduling-cycle floor from [[lorr-progress]]'s STEP-4 charter.

**How to apply:** The two cycles in question are Cycle 5 (RESWAP margin sweep, in flight) and Cycle 6. "No promise" = neither produces a promotion clearing the ~±210 stress-suite noise band. If BOTH fail → STOP the Scheduling loop, fix the line at lifelong-c89 @ 15940 (+9.1% over the +126% baseline), and pivot to the **Combined track** (build a Combined benchmark = LaCAM ON, unset LORR_LACAM_MAX_CELLS; scheduler + our planner together). This OVERRIDES the earlier "≥15 Scheduling cycles before Combined" floor. If either C5/C6 DOES promote, the ceiling isn't reached — keep going on Scheduling. Cost is not a concern [[lorr-cost-no-concern]].

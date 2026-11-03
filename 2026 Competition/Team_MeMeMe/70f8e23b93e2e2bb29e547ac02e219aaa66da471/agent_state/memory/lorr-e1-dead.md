---
name: lorr-e1-dead
description: "E1 TAILGATE is DEAD (13 Jul 2026) — de-promoted, structurally unfixable; the MCP cell-ownership law every future executor lever must obey"
metadata: 
  node_type: memory
  type: project
  originSessionId: b9b5c444-44a2-49dd-a9d8-247c85fe43b3
---

## E1 TAILGATE = DEAD (RUN 9 / C-EXEC-3, 13 Jul 2026). Do NOT revisit.

`LORR_TG` is now **default OFF** in `default_planner/default_executor.cpp` (unset ⇒ stock MCP path,
byte-identical). RUN 9's only "win" is gone ⇒ **net executor gain to date = 0**.

**Evidence** (executor-isolated: `LORR_LACAM_MAX_CELLS=1 LORR_SCHED_MAX_CELLS=1` = ref planner + stock
scheduler; `example_problems/random.domain/random-example_400.json`, 400 agents):
- counter=3, 5000 steps: **off 3362 tasks / 0 err vs on 645 / 9 err (−81%)**
- counter=10, 1000 steps: off 171 / 0 err vs on 158 / **2 err** — high counter does NOT save it

**Why it is unfixable, not mistuned.** MCP's collision- *and* deadlock-freedom is a **theorem** whose
precondition is *"an agent enters a cell only when it is the head of that cell's tpg queue."* E1
knowingly violates it. Its safety argument only proved *"this step does not collide"* (true — ActionModel
is a continuous swept-box test with OPEN intervals, so touching is legal). It never proved
**completability** — and completability fails **by construction**: `Counter::tick()` wraps count to 0 at
maxCount, so an observed `a <= maxCount-1`; the criterion `b+1 <= a` therefore **never** grants the
completing tick. A tailgater **parks forever at `count = maxCount-1`** with its box protruding into a cell
it does not own (2/3 of a cell at counter=3, **9/10 at counter=10** — higher precision is *worse*), while
planner / other agents / ActionModel all still reason with "cell occupancy == tpg order". The errors are
real physical conflicts (`"Agent waits instead of F: requested motion conflicts with resolved agent j"`,
j arbitrary) = legitimate movers hitting the protruding box.

**Both repairs falsified.** (R1) STOP instead of the unconditional GO for mid-edge agents in the non-FW
branch: the probe went 1→0 (patch demonstrably worked) but **errors were unchanged and throughput still
collapsed** ⇒ real path, not the driver. (R2) tick precision: counter=10 makes it *worse*.

## THE LAW — write this on the wall for every future executor lever

> **To exploit MCP's conservative headway you must change WHO OWNS the cell (reorder the tpg, with
> reachability + cycle guards), NEVER enter a cell you do not own.**

This **re-validates E2's design** (its 0-err on IRON-07 was not luck — it re-derives every GO/STOP from the
FINAL tpg after mutating it) and puts **E4 FLOWSTAGE squarely in the legal family**. Any new idea must first
answer: *does it let an agent enter a cell it is not the head of?* If yes, it is dead on arrival.

Related: [[lorr-run9-execution]], [[lorr-progress]], [[lorr-overfit-lesson]], [[lorr-local-setup]].

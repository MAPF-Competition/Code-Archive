---
name: lorr-executor-tapped
description: "Why the LoRR Execution track looks structurally tapped (13 Jul 2026) — TPG queues too short to reorder, horizon only 2-7 actions; caps the whole ordering-lever family"
metadata: 
  node_type: memory
  type: project
  originSessionId: b9b5c444-44a2-49dd-a9d8-247c85fe43b3
---

## The Execution track is structurally capped. Net gain after 4 cycles = 0.

Ledger: E1 TAILGATE **DEAD** ([[lorr-e1-dead]]), E2 SES-2P correct but value unmeasurable (parked off),
E3 delay-bypass triaged out (low ceiling), **E4 FLOWSTAGE dead at Gate A** (13 Jul — killed by a probe-only
build in ~30 min, zero lever code written).

## The two structural facts that cap EVERY executor lever

**1. There is nothing to reorder.** Measured on the stock executor (probe only): contested TPG queues are
**mean length 2.0–2.3, max 4**. The head must be **pinned** (an agent physically in the cell, or mid-FW into
it — pinning it is the E1 law). ⇒ the permutable suffix is typically **ONE element** ⇒ any reordering lever
is a literal no-op. This caps E2 and E4 alike, on every map, at every agentCounter, and retroactively
explains why E2's value was never measurable.

**2. The horizon is 2–7 actions.** `window_size = min_comm_time / (action_time · agentCounter) + 1`, and
`min_plan_steps` (src/MAPFPlanner.cpp) uses the **same formula** ⇒ **plan depth == window size** ⇒ you cannot
stage deeper. (This also kills E5's premise.)

## The measurement that mattered (reusable pattern)

Gate A separated two things that look identical from outside:
- **M1** = staged actions truncated by the window sim (agents losing their whole buffer) = *"is there slack?"*
- **M3** = fraction of contested-queue adjacent pairs ordered AGAINST the executor's compressed clock (staging
  strips `W`/`NA`, so tpg order ≠ readiness) = *"is that slack an ORDERING artifact?"*

On the crowded instance: **M1 = 10.3% (slack is REAL) but M3 = 4.3% (the order is already 95.7% right)**
⇒ agents are blocked because the cell ahead is **genuinely** occupied, not because they were mis-ordered
⇒ **you cannot re-sort your way out of a jam in which everyone is already queued correctly.** On CITY (E4's
target family) there is barely any slack at all (M1 1.2%).
**General:** always separate *"the loss exists"* from *"the loss is caused by the thing my lever fixes."*

## Kit gotcha (cost us one wasted run; will bite again)
`src/driver.cpp` ends with **`_exit(0)`**, which **bypasses static destructors** — instrumentation that
reports at program exit prints **nothing** and looks like it never fired. Use periodic reporting.

Related: [[lorr-e1-dead]], [[lorr-overfit-lesson]], [[lorr-run9-execution]], [[lorr-progress]].

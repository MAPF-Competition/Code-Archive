---
name: lorr-benchmark-fidelity
description: "CRITICAL (13 Jul 2026) — mock26 is OFF-DISTRIBUTION: agentCounter is 3 in ALL 7 official examples, mock26 spreads 3-10. Measure at the official operating point or the conclusion is void."
metadata: 
  node_type: memory
  type: project
  originSessionId: b9b5c444-44a2-49dd-a9d8-247c85fe43b3
---

## mock26 is OFF-DISTRIBUTION. This is the common root cause of the E1 disaster AND of a premature "the executor is tapped" verdict.

**The official example instances (`Start-Kit/example_problems/*/*.json`) — the best evidence we have about the
evaluation distribution — are ALL `agentCounter = 3`:**

| instance | teamSize | agentCounter | pDelay | delay |
|---|---|---|---|---|
| bos-example_600 | 600 | **3** | 1% | 10–25 |
| orz-example_1800 | 1800 | **3** | 0.1% | 5–20 |
| iron-example_10000 | 10000 | **3** | 0.1% | 15–40 |
| maze-example_40 | 40 | **3** | 0.03% | 5–12 |
| random-example_400 | 400 | **3** | 1% | 1–4 |
| room-example_150 | 150 | **3** | 1% | 10–30 |
| fulfill-example_2500 | 2500 | **3** | 0.3% | 2–8 |

**Our self-generated `mock26` (238 instances):** agentCounter spread **3–10** (only ~12% at 3), pDelay up to
**2%**, maxDelay up to **200** (official max: 40). ⇒ **88% of our benchmark runs at an agentCounter that never
appears in any official instance, with delays up to 5× the official maximum.**

## Why this is not a detail

`agentCounter` sets `window_size = min_comm_time / (action_time · agentCounter) + 1` — i.e. **how far the
executor can see**. It is *the* parameter that decides how much slack the executor has at all. Measuring at
the wrong counter measures a different problem.

Same Gate-A probe, different operating points:
- CITY-21 @ counter=4 (mock26, off-distribution): lost-action rate **1.2%**, blocked agents **0.01%**
- random-example_400 @ counter=3 (**official**): lost-action rate **10.3%**, blocked agents **21.95%**

**≈10× more slack at the official operating point.** The "executor is tapped ⇒ pivot to Combined" verdict was
formed on off-distribution data and had to be RETRACTED. And **E1 was promoted at agentCounter = 10 — a value
that appears in no official instance at all.**

## RULES (do not break these again)

1. **The official `example_problems/` instances are the ground truth for the evaluation distribution.** Probe
   and gate THERE first. mock26 is a supplementary sweep, not the reference.
2. **Never promote or kill a lever on an off-distribution parameter** — least of all one chosen because it
   "amplifies the effect". That is exactly how E1 died. See [[lorr-overfit-lesson]].
3. Official delays are MILD (pDelay ≤ 1%, duration ≤ 40 ticks) ⇒ delay-robustness levers (E2/E3) genuinely
   have a low ceiling, and the executor's real slack at the official operating point lies elsewhere (the
   window sim's truncation waste: 22% of agents lose their whole staged buffer every episode).

Caveat: only 7 official examples exist; the real evaluation set could vary agentCounter. But 7/7 at 3 is the
strongest evidence available, and it is the operating point we must optimise for by default.

Related: [[lorr-e1-dead]], [[lorr-overfit-lesson]], [[lorr-executor-tapped]], [[lorr-local-setup]].

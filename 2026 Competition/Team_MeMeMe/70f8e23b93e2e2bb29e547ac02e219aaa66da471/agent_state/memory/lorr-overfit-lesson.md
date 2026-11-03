---
name: lorr-overfit-lesson
description: Methodology lessons paid for in blood by the E1 disaster (13 Jul 2026) — how NOT to promote a lever
metadata: 
  node_type: memory
  type: feedback
  originSessionId: b9b5c444-44a2-49dd-a9d8-247c85fe43b3
---

The E1 TAILGATE disaster ([[lorr-e1-dead]]) was a **process failure**, not just a bad idea. Three rules,
each bought with a real regression:

**1. Never promote on a single instance — especially not on a parameter chosen to amplify the effect.**
E1 was promoted on RANDOM-06 alone, with `agentCounter` deliberately set to **10** "to max the effect".
That is exactly the parameter that best *hid* the bug (on that open map the front agent rarely stalls, so
the landmine is never stepped on). We picked the test condition for signal strength and bought overfit.
**Why:** a lever's failure mode usually lives in the regime you excluded to get a clean signal.
**How to apply:** promotion requires multi-instance × multi-parameter, deliberately including the settings
an adversary would pick — crowded, low-counter, high-stall.

**2. "0 errors" is not a correctness proof — it is one sample of a precondition holding.**
E1's clean run meant "we did not step on the mine here", not "there is no mine".
**Why:** correctness is a property of the invariant, not of a sample.
**How to apply:** argue from the invariant first (*what does this break?*), then confirm empirically.

**3. NEVER explain away a nonzero error count.** `random-example_400` showed **16 errors** and it was
written off in memory as "congestion / directed-dependency-cycle waits, not crashes". FALSE — those 16
were E1 emitting illegal actions, the very bug that later cost −81% throughput. The alarm rang for days.
**Why:** a narrative explanation of an error costs nothing and buys silence.
**How to apply:** structural-zero law — any nonzero error count must be explained by *mechanism*, never
by narrative, before anything else proceeds.

**What went RIGHT here (keep doing this):** the mechanism gate ran *before* the outcome gate — a probe
proved the bad state existed only with the lever on (0 hits off, >0 on) before any throughput claim. And
the leading hypothesis was then **falsified by its own repair** (R1 closed the proven path, probe 1→0, yet
errors and throughput did not budge), which is what exposed the real driver.
**How to apply:** do not fall in love with a mechanism just because you confirmed it exists — check that
it *quantitatively* accounts for the damage.

Related: [[lorr-e1-dead]], [[lorr-progress]], [[lorr-fast-iterate]].

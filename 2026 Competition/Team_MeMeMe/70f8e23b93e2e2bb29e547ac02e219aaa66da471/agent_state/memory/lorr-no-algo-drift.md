---
name: lorr-no-algo-drift
description: "User directive (13 Jul 2026): compliance/refactor work must NOT touch the algorithm or its flags. Prove equivalence byte-for-byte; don't just claim it."
metadata: 
  node_type: memory
  type: feedback
  originSessionId: b9b5c444-44a2-49dd-a9d8-247c85fe43b3
---

**User, during the compliance migration (13 Jul 2026): "任何都不要改动" / "我们planner 的 flag 也不要调整."**

When moving code for compliance (or during any refactor), the algorithm and **all of its flags/defaults**
must stay **exactly** as they are. No "while I'm in here" tuning, no re-defaulting, no dropping features.

**Why:** the planner (c72) and scheduler (c92) lines are the product of 80+ measured cycles. Silent drift
during a refactor is untraceable — a later regression could not be attributed to the refactor versus the
tuning. "Behaviour-preserving" must mean *provably* behaviour-preserving.

**How to apply:**
1. Make only mechanical transforms — move the file, add `static` for internal linkage, rename entry points,
   swap includes. Nothing else.
2. **Prove equivalence, don't assert it:** programmatically UNDO the mechanical transforms and diff against
   the original — it must come back **byte-for-byte identical**. We ran exactly this on 13 Jul for both
   `src/our_planner.cpp` and `src/our_scheduler.cpp`; both were identical.
3. Then confirm with a paired A/B on the same instances (must land inside the ±0.8% noise floor, 0 errors).

**Corollary — do NOT "hardcode the env-var defaults."** I had suggested that (the eval box sets no `LORR_*`,
so `getenv`-gated features run at their defaults). It is **unnecessary** for the planner/scheduler: the
defaults ALREADY encode the champion line (`lg_on`, `lg_window=24`, `cw=0.01`, LaCAM on; scheduler RESWAP
4/10). Rewriting them would be exactly the drift this rule forbids. That advice only ever mattered for a
feature whose default was OFF but which we intended to ship ON — and no such feature exists now.

Related: [[lorr-submission-compliance]], [[lorr-overfit-lesson]], [[lorr-progress]].

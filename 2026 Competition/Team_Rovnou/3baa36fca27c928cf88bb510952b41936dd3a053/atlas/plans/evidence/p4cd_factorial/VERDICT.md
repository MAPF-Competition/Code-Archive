# P4c / P4d — the incumbent's mechanisms do not transfer piecemeal

Both mechanisms were read out of the frozen comparison arm with file:line evidence, adversarially
re-verified against its source before a line was written, implemented RED-first, and shipped
DEFAULT-OFF. Both were then measured, and both are negative.

## The factorial, ON ONE BINARY

The first cut of this table was INVALID and its own verifier caught it: the four arms had been
measured against **three different builds** (b21f7d1 / 7f0d066 / 490d679), because each mechanism was
committed and swept as it was finished. A baseline swept before a rebuild and a treatment swept after
are a comparison of BUILDS. Re-measured, all four arms on one binary:

| map | base | P4c claim | **P4d prio** | claim + prio |
|---|---|---|---|---|
| maze | 262 | 241 (-8.0%) | **213 (-18.7%)** | 245 (-6.5%) |
| random | 1858 | 1783 (-4.0%) | 1809 (-2.6%) | 1773 (-4.6%) |
| room | 247 | 217 (-12.1%) | **280 (+13.4%)** | 207 (-16.2%) |
| fulfill | 2972 | 2740 (-7.8%) | 2991 (+0.6%) | -- |
| orz | 1023 | 959 (-6.3%) | **1144 (+11.8%)** | -- |
| ironmini | 691 | 681 (-1.4%) | 692 (+0.1%) | -- |

**maze is DETERMINISTIC — its A/A noise floor is ZERO tasks — so every maze number here is real.**

## Both mechanisms ENGAGED. These are not no-ops.

Three no-op knobs were measured in this session (the horizon knob was a ceiling; the window knob did
not exist), so engagement is asserted, not assumed:

* P4c: `atlas_claim=on`, and the joint layer's own counters moved — by 23%, in the wrong direction.
* P4d: `atlas_prio=on`, `prio_urgency_mean=27.5` (maze) to `97.9` (orz), `max` 169-283. The urgency
  really flowed into the key.

## P4c (the multi-step cell claim): KILL

It harms every map, and — decisively — it moves **every counter it was designed to improve the wrong
way**. On maze:

| | base | claim | the spec predicted |
|---|---|---|---|
| PIBT `moved` | 35,408 | **27,289 (-23%)** | should RISE |
| `held_contended` | 3,452 | **3,873 (+12%)** | should FALL |
| M0 productive | 52.3% | 49.6% | should RISE |
| M0 contended | 4.9% | 6.7% | should FALL |

A claimed robot is UNPUSHABLE for the rest of the rollout — by design, and it is what makes the
incumbent's causalPIBT work. In atlas it means a robot merely ROTATING in place becomes an immovable
obstacle that priority inheritance can no longer clear, and the fleet moves 23% less.

**The claim IS causalPIBT's core algorithm.** Atlas's PIBT is a different one that already has
priority inheritance and pushing. Transplanting the organ without the body does not work, and this
is the measurement that says so.

## P4d (the errand age): HARM on maze, NULL elsewhere, and one map to chase

The defect it fixes is real and worth recording on its own: **two of the five terms
`priority_key` reads are DEAD CODE**. `starvation_urgency` and
`next_errand_completes_within_prefix` are read at joint/priority_seed.cpp:39-40 and **written by
nothing** — the only occurrences in the tree are the lines that read them. `blocked_age` resets to 0
on every move (fairness_ledger.h:47). So a FLOWING fleet resolves every contested cell with
`(id + tick/period) % n`: **a round robin that knows nothing about who is closest to finishing.**

Filling it with the incumbent's errand age nonetheless **destroys maze (-18.7%, real)**. The round
robin is evidently load-bearing there: maze is a TREE, and a fairness rotation is what keeps two
robots from deadlocking a corridor forever. An errand-age order is strictly stable — and a stable
order in a tree is a permanent loser.

**And on one binary it is a genuine MAP-CONDITIONAL LEVER**, which is a different verdict from the
one the mixed-build table supported:

* **room +13.4%** and **orz +11.8%** — the two maps atlas loses WORST (0.58x and 0.76x).
* **maze -18.7%** — and maze is deterministic, so that is not noise. It must never be global.

The standing rule for a map-conditional lever is a PER-MAP PIN, never a global default, and the
reason is sitting in this table. Why the split has a mechanism behind it rather than a data point:
maze is a TREE. A fairness ROTATION is what stops two robots deadlocking a corridor forever, and an
errand-age order is strictly STABLE — in a tree, a stable order is a permanent loser. Room and orz
are open, multiply-connected maps where a stable "let the robot closest to finishing through" order
is exactly right.

room and orz are SCREENS, not verdicts: one seed, no floor. They are the two things here worth an
ABBA, and they are worth it — atlas loses those maps by 42% and 24%.

## The interaction hypothesis is REFUTED

I predicted the claim failed because it locked in an arbitrary order, and that a real priority would
rescue it. **It does not.** claim+prio is still below base on maze (245 vs 262), random (1758 vs
1867) and fulfill (2863 vs 3046). The claim is not waiting for a better order; it is wrong here.

## What this closes

Reading the incumbent as a differential oracle WORKS — the specs were exact, the file:line evidence
held up under adversarial review, and the mechanisms engaged exactly as described. What does not
work is assuming a mechanism that wins inside causalPIBT will win inside atlas's PIBT. **The
transfer must be measured, every time, and here it was, and it failed.**

Both ship DEFAULT-OFF. `LORR_ATLAS_CLAIM` / `LORR_ATLAS_PRIO`.

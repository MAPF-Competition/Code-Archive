# P4d, re-measured on a fixed binary. The headline win was mostly a bug.

`bash verify.sh` re-derives every number from the 160 raw arm logs here.

## This SUPERSEDES `../p4d_abba/`

That verdict said **five wins, up to +14.45% on room**. It was measured on a binary carrying two
defects — and **both were inside the mechanism under test**:

1. **The priority depended on the clock.** `inputs` is default-constructed with
   `starvation_urgency = 0`, and the loop that fills it BREAKS at `Tier::RefreshHeads` — one third of
   the window. Every robot past the break was ranked as though it had picked its task up that
   instant, and the cut set was a **rotating tail** (`start_r = plan_gen_id_ % robot_count_`): a
   different arbitrary slice of the fleet demoted every window. Fixed: `424cd6c`.
2. **The anti-starvation backstop was demoted below seniority.** The errand age is equal-rate
   monotone, so `starvation_rank` essentially never ties, so `blocked_age_rank` and `fairness_rank`
   became **structurally unreachable**. maze seed 5 livelocked: `no_progress_max=0.441` against a
   named bar of 0.10, on an arm whose control read 0.000. Fixed: `99c8e0a`, with the bar itself
   chosen by measurement (`78ed58f`).

**The old numbers did not measure the errand age. They measured the errand age plus two bugs.**

| instance | old (buggy) | **new (fixed)** |
|---|---|---|
| room | +14.45% **WIN** | **+0.23% null** |
| random_hi | +10.14% WIN | +4.01% WIN |
| bos | +7.92% WIN | +4.60% WIN |
| orz | +5.09% WIN | +1.97% WIN |
| orz_lo | +3.49% **WIN** | **+1.00% null** |

## The result

Paired, 8 delay seeds, one binary per comparison, both arms named out of the binary's own banner,
control arms asserted to carry zero urgency.

| instance | mean | % | 95% CI | seeds | p | verdict |
|---|---|---|---|---|---|---|
| **bos** | +47.75 | **+4.60%** | [+9.38, +86.12] | 7/8 | .0703 | **WIN** |
| **random_hi** | +34.25 | **+4.01%** | [+6.91, +61.59] | 7/8 | .0703 | **WIN** |
| **orz** | +21.38 | **+1.97%** | [+10.79, +31.96] | 8/8 | **.0078** | **WIN** |
| orz_lo | +8.38 | +1.00% | [-0.90, +17.65] | 7/8 | .0703 | null |
| room | +0.50 | +0.23% | [-22.93, +23.93] | 5/8 | .7266 | null |
| maze_hi | +0.38 | +0.29% | [-12.78, +13.53] | 3/8 | .7266 | null |
| ironmini | +1.12 | +0.17% | [-2.52, +4.77] | 3/8 | 1.000 | null |
| fulfill | -12.25 | -0.40% | [-64.61, +40.11] | 3/8 | .7266 | null |
| random | -19.25 | -1.04% | [-47.82, +9.32] | 2/8 | .2891 | null |
| maze | -6.50 | -2.43% | [-21.79, +8.79] | 4/8 | 1.000 | null |

**Three wins of ten. Not one CI below zero. And `busy_after_deadline=0` on all 160** — the field
expansion and the PIBT step are both bounded now, which they were not before.

## ⛔ RETRACTED (2026-07-14) — I COUNTED GATE FLIPS INSTEAD OF TESTING THE QUANTITY

This section previously read:

> FAIL — AND THE TREATMENT FAILS IT MORE OFTEN THAN THE CONTROL. That is a liveness
> regression, and a task count does not buy it.
> `GATE_no_progress (<= 0.10)`: **27 of 80 control arms FAIL. 28 of 80 treatment arms FAIL.**

**That was wrong, and the error is one I have a written rule against.** `27 vs 28` is **one seed on
maze_hi** crossing a binary threshold. Tallying which side of a bar a number landed on is not a
test; the test is the paired comparison of the number itself. Run properly, on the same 160 logs:

| `no_progress_max` (bar 0.10) | paired Δ across all 10 instances |
|---|---|
| every instance | −0.038 … +0.005, **every 95% CI spans zero** |

**There is no `no_progress` regression.** And on the two largest instances, measured afterwards for
the owner's gates, P4d **improves** it: `iron` 0.731 → 0.696, CI [−0.042, −0.028].

## THE HARM IS REAL, BUT IT IS IN THE OTHER GATE — `starved`

| instance | `starved` A → B | 95% CI | task Δ |
|---|---|---|---|
| **room** | 0.4284 → **0.4659** | **[+0.0227, +0.0523]** | +0.23% (null) |
| **random** | 0.2111 → **0.2182** | **[+0.0023, +0.0119]** | null |

Both CIs exclude zero, and both instances are ones where P4d delivers **no throughput at all**. The
mechanism is coherent: ranking by how long a robot has held its errand makes the robots that just
got one wait longer. Where that buys throughput it is a trade. On room and random it is a pure loss.

**And the control column is still the louder number.** The shipped baseline fails its own named
liveness gates on more than a third of all runs — on `iron`, `no_progress` is **0.731** against a bar
of 0.10, on all 8 seeds, in the CONTROL arm. That is not P4d's doing, no verifier in this repository
had ever read it, and it is the subject of `../baseline_liveness/`.

## Status

**P4d does not ship on this evidence — but the reason is `starved`, not `no_progress`.**

The owner's two pre-flip gates are now RUN and both **PASS**, and both are **WINS**
(`fulfill_hi` +4.37% 8/8 p=.0078; `iron` +3.11% 7/8) — see `../p4d_owner_gates/`. That makes the
throughput picture **five wins, zero losses**: `bos` +4.60%, `fulfill_hi` +4.37%, `random_hi` +4.01%,
`iron` +3.11%, `orz` +1.97%.

What blocks it is the owner's **second** condition — *no significant harm to any measured object*.
`starved` on **room** (+0.0375, CI [+0.023, +0.052]) and **random** (+0.0071, CI [+0.002, +0.012])
is significant harm, on two instances that gain nothing. The owner has ruled out a map pin, so the
submission default **stays OFF** — which is exactly the state the owner instructed for this period.

The open question is whether the `starved` harm can be removed without giving back the five wins.
That is a mechanism question, and it is not this node.

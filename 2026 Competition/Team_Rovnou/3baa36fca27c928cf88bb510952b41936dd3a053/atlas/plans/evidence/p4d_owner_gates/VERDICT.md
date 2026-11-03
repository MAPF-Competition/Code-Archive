# P4d — the owner's two pre-flip gates, and a correction I owe

## The gates the owner made mandatory

> 「次の2条件は反転前の必須ゲートです。1. fulfill_hi と full iron で、締切・ledger・schedule error
> が clean。2. 同一バイナリの full-stack ABBA で、いずれにも有意な害がない。」

### Condition 1 — fulfill_hi and full iron, clean: **PASSED**, and both are WINS

| gate | mean Δ | 95% CI | wins | sign p | verdict |
|---|---|---|---|---|---|
| `fulfill_hi` (5,000 robots) | **+133.50 (+4.37%)** | [+62.57, +204.43] | 8/8 | **0.0078** | **WIN** |
| `iron` (3.44M cells, full) | **+49.62 (+3.11%)** | [+25.54, +73.71] | 7/8 | 0.0703 | **WIN** |

Every `run_instance.sh` gate passed on all 32 arm logs (both scripts exited 0):
`busy_after_deadline=0` everywhere, the supply ledger closes (eq1=eq2=1), zero planner and
zero schedule errors, one binary per comparison, and both arms named themselves out of the
binary's own banner.

**A caveat I will not round away:** the two gates ran from two different commits — `30b365b`
and `6b53de5` — because a concurrent session committed to the branch between my two launches
and `remote_abba.sh` pushes whatever HEAD is. The diff between those commits touches no
compiled source (`.py` tooling, fixtures, docs, and `atlas/Makefile`, which builds the test
suite and not `lifelong`). Each ABBA is internally one-binary — `abba.sh` asserts that and it
held. But *I cannot claim the two gates ran the same binary*, because `bin_sha` differs and
`bin_sha` is not reproducible across builds. What I can claim is what each gate measured
against its own control, which is what the condition actually asks.

### Condition 2 — no significant harm anywhere: **FAILED**, and not for the reason I gave

I previously reported that P4d "fails the liveness gate more often than the control
(`GATE_no_progress`: 27/80 vs 28/80) — that is a liveness regression, and a task count does not
buy it."

**That was wrong.** The difference was **one seed on maze_hi** crossing a binary threshold. The
paired comparison of the continuous quantity is **null on all ten instances**:

| | `no_progress_max` Δ (bar 0.10) | verdict |
|---|---|---|
| all 10 instances | −0.038 … +0.005, every CI spans zero | **NULL — no regression** |

Counting binary gate flips instead of testing the quantity is exactly the error I have written
a rule against. There is no `no_progress` regression.

On the two gate instances themselves, P4d does not harm liveness — on `iron` it **improves both
gates**, and the improvement is significant:

| gate instance | `no_progress_max` A → B | `starved` A → B |
|---|---|---|
| `fulfill_hi` | 0.038 → 0.026 (null) | 0.466 → 0.468 (null) |
| **`iron`** | **0.731 → 0.696**, CI [−0.042, −0.028] **better** | **0.533 → 0.515**, CI [−0.022, −0.014] **better** |

Read `iron`'s control column again: **`no_progress` = 0.731 against a bar of 0.10.** On the largest
map in the portfolio, **73% of the robots that have an errand have not moved in 300 ticks** — in
the *shipped baseline*, on all 8 seeds. That is not P4d's doing and P4d cannot fix it; it is the
large-map route-supply defect, and it dwarfs everything this node measures.

**But on the full portfolio there IS harm, in the OTHER liveness gate — `starved`:**

| instance | starved A → B | 95% CI | task Δ |
|---|---|---|---|
| **room** | 0.4284 → **0.4659** | **[+0.0227, +0.0523]** | +0.23% (null) |
| **random** | 0.2111 → **0.2182** | **[+0.0023, +0.0119]** | null |

Both CIs exclude zero. Both instances are ones where P4d delivers **no throughput at all**. The
mechanism is coherent, not mysterious: ranking by how long a robot has held its errand means the
robots that just got one wait longer. On the maps where that trade buys throughput it is a trade;
on room and random it is a pure loss.

## The operative decision

The owner's own amendment permits a global default only when there is **no significant harm to
the measured objects**. There is: `starved` on room and random, both CIs above zero.

**The submission default therefore stays OFF** — which is exactly the state the owner instructed
for the pending period, so nothing changes operationally. What changes is the reason: it is not
`no_progress` (I was wrong), it is `starved`, and it is real.

Five instances win and none lose on throughput (`fulfill_hi` +4.37%, `bos` +4.60%, `random_hi`
+4.01%, `iron` +3.11%, `orz` +1.97%). The owner has ruled out a map pin, so P4d does not ship as
it stands. The open question is whether the `starved` harm can be removed without giving back the
five wins — that is a mechanism question, not a measurement one, and it is not this node.

## Reproduce

```
bash atlas/tools/remote_abba.sh fulfill_hi 3000 8 "" "LORR_ATLAS_PRIO=1" "atlas_prio=off" "atlas_prio=on"
bash atlas/tools/remote_abba.sh iron       3000 8 "" "LORR_ATLAS_PRIO=1" "atlas_prio=off" "atlas_prio=on"
bash atlas/plans/evidence/p4d_owner_gates/verify.sh
```

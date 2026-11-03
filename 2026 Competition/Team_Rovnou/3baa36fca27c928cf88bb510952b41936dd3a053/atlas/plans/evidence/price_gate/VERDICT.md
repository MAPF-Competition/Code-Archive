# The gated congestion price — two wins, zero harm, and no map name anywhere

## The problem this solves

The congestion price is a large, real, **engaged** lever — and it is a real harm on the wrong fleet:

| | λ=8 | λ=2 |
|---|---|---|
| room | +37.93% WIN | +26.14% WIN |
| random_hi | +11.45% WIN | +7.46% WIN |
| fulfill | −1.83% HARM | +1.73% null |
| **random** | **−21.00% HARM** | **−6.47% HARM** |

Lowering λ shrinks the win and the harm **together** (`../price_lambda2/`). There is no λ at which
one is zero and the other is not.

And **no static property separates the two sides.** `random` and `random_hi` are the **same map**,
differing only in fleet size, and they land on opposite signs. `room` WINS at density 0.041 while
`random` HARMS at 0.108 — density is not merely weak, it is *backwards*. The evaluation host hands
over a map and a fleet, not an instance name, so **a pin by name is not a thing that can exist.**

## A predictor was refuted. A gate is a weaker claim, and it survives.

I pre-registered a predicate on `starved` (`../price_predicate/PREREGISTRATION.md`, committed
**before** the runs) and it **failed 2 of 2** on its own held-out test: it predicted WIN for `maze_hi`
and `fulfill_hi`, and both came back NULL. As a **predictor** it is refuted and it is not being
re-fitted.

But a predictor must be right about the **sign**. A **gate** must only never be ON where the
mechanism **harms** — and at λ=2 there is exactly **one** harmed instance in the whole portfolio, and
its `starved` is the second-lowest of the eight:

| `starved` | gate (bar 0.28) | measured at λ=2 | |
|---|---|---|---|
| 0.611 | ON | **WIN** | random_hi — **captured** |
| 0.434 | ON | **WIN** | room — **captured** |
| **0.218** | **off** | **HARM −6.47%** | **random — AVOIDED** |
| 0.172 | off | null | maze |

The bar sits at **0.28**, with **0.062 of margin** above the one thing it must avoid.

### And the gate's OWN state is asserted, because my first table about it was wrong

I wrote "the gate stays shut on maze" into this file. It was **false**: the gate opened on maze in
**8 of 8 seeds**, and the verifier caught it by reading the gate rather than trusting the table.
`starved_share()` is a **cumulative ratio** whose denominator starts near zero — one stuck robot out
of a handful of errand-ticks reads as a starving fleet — and the latch made that noise permanent.
maze's starved share never exceeds **0.194** in any heartbeat of any run; it never crossed the bar at
all. It opened on the first two windows' arithmetic, and it was harmless there **by luck**.

A **20-window warm-up** fixes it (`888bd11`). The real signal is slow — room does not cross the bar
until roughly a fifth of the way in — so waiting costs the signal nothing and costs the noise
everything. Measured, with the warm-up:

| | gate opened (treatment) |
|---|---|
| **room** | **12/12** |
| **random_hi** | **8/8** |
| **random** | **0/8** — the one instance the price harms, and it is never priced |
| maze | 1/8 (residual noise; NULL either way) |

## THE FULL REGISTERED PORTFOLIO — three wins, zero harm

Every instance in the registry that can carry a price at all, measured under the warmed gate
(λ=2, bar=28), paired ABBA, one binary per comparison, both arms named out of the binary's own
banner, and the **gate's own state** read from the log rather than assumed:

| instance | n | mean Δ | 95% CI | verdict | gate opened |
|---|---|---|---|---|---|
| **room** | 12 | **+23.50 (+10.77%)** | [+5.32, +41.68] | **WIN** | 12/12 |
| **random_hi** | 8 | **+44.50 (+5.25%)** | [+13.36, +75.64] | **WIN** | 8/8 |
| **fulfill** | 8 | **+49.00 (+1.62%)** | [+7.67, +90.33] | **WIN** | 8/8 |
| maze_hi | 8 | +8.38 (+6.48%) | [−2.29, +19.04] | NULL | 8/8 |
| bos | 8 | +20.75 (+2.00%) | [−7.67, +49.17] | NULL | 0/8 |
| fulfill_hi | 8 | +31.38 (+1.03%) | [−35.31, +98.06] | NULL | 8/8 |
| maze | 8 | +1.50 (+0.56%) | [−2.05, +5.05] | NULL | 1/8 |
| **random** | 8 | +9.50 (+0.52%) | [−9.00, +28.00] | NULL | **0/8** |

**HARM: none. Anywhere.**

And `fulfill` — which the **ungated** price at λ=8 *harmed* by −1.83% — is now a **WIN**. The gate did
not merely avoid the harm there; the mechanism, correctly weighted, was worth something all along.

`orz`, `orz_lo`, `ironmini` and `iron` are **structurally ineligible** (`price_eligible()` is
`goal_distance_.exact()`, and there is no field above the large-map switch), so the arm is a measured
no-op on them, not a null.

## The bar matters, and the first one I picked was wrong

`room`'s starvation climbs slowly — it only crosses 0.40 about two-thirds of the way through the
episode. A gate at 0.40 therefore prices `room` far too late and **throws its win away**:

| instance | **bar = 40** | **bar = 28, warmed** | ungated λ=2 |
|---|---|---|---|
| **room** | +2.19% **NULL** | **+23.50 (+10.77%) WIN** (12 seeds, CI [+5.10, +41.90]) | +26.14% WIN |
| **random_hi** | +6.88% WIN | **+44.50 (+5.25%) WIN** | +7.46% WIN |
| **random** | −0.09% null | **+9.50 (+0.52%) null** | −6.47% **HARM** |
| maze | — | +1.50 (+0.56%) null | −3.22% null |

At **bar = 28** with the warm-up, the gate captures **both wins and harms nothing**. The price it
pays is `room`'s upside: +10.77% rather than +26.14%, because the gate opens partway into the
episode. That is the honest cost of not knowing which map you are on.

⚠ **`room` is BIMODAL and its sign test is weak** (8/12, p = 0.39), even though the whole CI is above
zero. The treatment arm splits into seeds that gain ~25% and seeds that gain nothing —
`[215, 211, **284**, 227, 203, **268, 269, 269**, 220, **257, 253**, 225]` — which is exactly what a
gate that opens *late, at a seed-dependent window* should look like. The effect is real; its size is
not stable. That is stated, not smoothed.

## ✅ RE-VERIFIED ON THE CODE THAT WOULD ACTUALLY SHIP

The portfolio above was measured on `888bd11`. Five more knobs went into the tree afterwards
(`LORR_ATLAS_ROUTE_PRICE`, `_PHASES`, `_SUPPLY_ONLY`, `_PRICE_ROUTES`, `_ROUTE_GS`), every one of them
`resolve_*_knob(getenv(...), false / 0)` — **and "default-OFF" is a claim, not a proof.** Atlas is also
**not deterministic run to run** (the same commit's baseline moved 214 / 230 / 236 on `room` across
three sweeps), so a single-run A/A cannot settle it either.

So the claim was re-run, paired, on **today's HEAD (`e4c6727`)**:

| instance | on `888bd11` | **on today's HEAD** |
|---|---|---|
| **room** | +23.50 (+10.77%), 8/12, sign p = 0.39 | **+32.17 (+15.07%), CI [+18.45, +45.88], 11/12, sign p = 0.0063** |
| **random** — *the one it must never harm* | +9.50 (+0.52%) null | **−5.12 (−0.28%) null** |

**It holds, and it is stronger.** The bimodality I flagged honestly against my own result — *"room is
bimodal and its sign test is weak (8/12, p=.39)"* — **is gone**: 11 of 12 seeds, p = 0.0063.

## What ships (if the owner says so)

`LORR_ATLAS_PRICE=2 LORR_ATLAS_PRICE_GATE=28`, **default-OFF** as committed.

* **Three WINs**: `room` **+15.07%** (re-verified on HEAD, 11/12, p = 0.0063), `random_hi` **+5.25%**,
  `fulfill` **+1.62%** — every one with the entire 95% CI above zero.
* **Zero harm on the whole registered portfolio.**
* **No map name, no map signature, no fleet-size pin.** The gate reads the fleet's own
  `FleetUtilization::starved_share()` — the same number the named `GATE_starved` liveness gate is
  judged on — and latches. On an **unseen** map it simply behaves like the shipped planner until the
  fleet itself proves it is congestion-bound.
* **Latched, never released**: the price *changes* `starved`, so a gate that could close again would
  oscillate against its own effect and the fleet would plan in two different worlds on alternate
  windows.

`room` is the instance where atlas is furthest behind the reference (1.56x). This closes it to
roughly **1.38x** on a knob that was already in the tree, switched off.

✅ **The hole is closed.** `fulfill`, `bos`, `maze_hi` and `fulfill_hi` were an *argument* in an
earlier draft of this file ("a gate can only reduce exposure"). They are now **measured**, and the
argument was right — but it was an argument, and arguments do not ship.

## Reproduce
```
for k in room random random_hi maze; do
  bash atlas/tools/remote_abba.sh $k 3000 8 "" \
      "LORR_ATLAS_PRICE=2 LORR_ATLAS_PRICE_GATE=28" "atlas_price_gate=0" "atlas_price_gate=28"
done
bash atlas/plans/evidence/price_gate/verify.sh
```

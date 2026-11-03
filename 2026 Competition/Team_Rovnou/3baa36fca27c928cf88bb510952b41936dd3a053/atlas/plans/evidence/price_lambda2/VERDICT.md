# λ=2 — the harm shrinks, but it does not go away, and that settles the shape of the fix

## Why this was run

At λ=8 the congestion price is **+37.93% on room** (8/8, p=.0078) and **−21.00% on random** (0/8).
If a smaller λ could keep the win and lose the harm, the price could ship as a **global default** and
the whole pin question would evaporate. So the λ that the screen said was gentlest was tested paired.

## Paired ABBA, 8 delay seeds, one binary, both arms named in their own banner

| instance | **λ=2** | (λ=8, for comparison) |
|---|---|---|
| **room** | **+57.38 (+26.14%) WIN** | +80.75 (+37.93%) WIN |
| **random_hi** | **+62.00 (+7.46%) WIN** | +95.88 (+11.45%) WIN |
| fulfill | +52.12 (+1.73%) NULL | −55.62 (−1.83%) **HARM** |
| maze | −8.62 (−3.22%) NULL | −15.25 (−5.69%) NULL |
| **random** | **−118.75 (−6.47%) HARM** | −387.25 (−21.00%) **HARM** |

## What λ=2 buys, and what it does not

It buys something real: **`fulfill`'s harm is gone** (−1.83% → +1.73% null), and `random`'s harm is
cut from −21.0% to −6.5%. At λ=2 there is **exactly one harmed instance in the portfolio**.

It does not buy a global default. `random` is still **HARM with the whole CI below zero**. Lowering
λ shrinks the win and the harm **together** — there is no λ at which one is zero and the other is
not, because they are the same mechanism seen on two different fleets.

## So the shape of the fix is settled

The price is **irreducibly map-conditional**, and no static property separates the two sides:
`random` and `random_hi` are the **same map** on opposite sides, differing only in fleet size, and
`room` WINS at a **lower** density (0.041) than `random` HARMS at (0.108). The evaluation host gives
no instance name, so a pin *by name* is not a thing that can exist.

What remains is a **runtime gate**, and λ=2 is what makes it safe: with only one harmed instance, a
gate has only one thing it must avoid — and `random`'s `starved` is **0.218**, the second-lowest in
the portfolio. See `../price_gate/`.

## Reproduce
```
for k in room random fulfill random_hi maze bos; do
  bash atlas/tools/remote_abba.sh $k 3000 8 "" "LORR_ATLAS_PRICE=2" "atlas_price=0" "atlas_price=2"
done
```

# Iter 7 — bg_reassign_guard low sweep {0,1,2,3} → PEAK at guard=3 (errors explode below 3)

Extend Iter6 down. dense, p16×t1, 10k. Raw: `iter7_guard_low_sweep.csv`. (Note: first launch hit a
transient SSH "Connection closed" during push → exit 255; relaunched cleanly after confirming the server
was up: 64 cores, load1=0, 119GB free.)

## finished + schedule errors by guard (low end)
| guard | 0 | 1 | 2 | 3 |
|---|--:|--:|--:|--:|
| dense Σ8 | 52278 | 52245 | 52595 | **52832** |
| vs g6 (51688) | +1.14% | +1.08% | +1.75% | **+2.21%** |
| total sched errors | **17028** | 3716 | 634 | 165 |

## Read: clean interior PEAK at guard=3
- Σ8 peaks at **guard=3** (52832); going lower (g0/g1/g2) does NOT help and lowers it slightly.
- **Schedule errors explode as guard→0** (g3 165 → g2 634 → g1 3716 → g0 17028): the guard exists to
  stop reassigning about-to-open tasks; without it the scheduler spams reassigns that the LoRR validator
  rejects ("task opened by other"). So g3 is the sweet spot: max throughput, still-low errors.
- **g3 cross-confirmed:** Iter6 g3=52722, Iter7 g3=52832 (Δ 0.2%), BOTH above the entire historical
  default-config Σ8 range (≤52307). Plus Iter6 within-run g3 vs g6 = +2.00%, and a monotone trend
  g3>g6>g9>g12. ⇒ **guard=3 is a CLEAN beyond-noise dense win (~+2.2%), not noise.** (Contrast sw, which
  was within-noise.)

## Mechanism
bg_reassign_guard = Manhattan "about-to-open" distance below which a not-yet-started task is NOT
reassigned. Default 6 was conservative; 3 lets the (adopted, +18%) reassignment re-home robots more
freely to closer tasks before they commit, raising finished — while staying above the error cliff.

## Gate (Iter 8, launched): fulfill-A guard={6,3}
guard is GLOBAL. On the 10k-agent warehouse, a lower guard means more reassignment of about-to-open
tasks → could raise "task opened by other" errors (fulfill-A had 187 at guard=6) or help throughput.
ADOPT guard=3 (kDefaults 6→3) only if fulfill-A is neutral-or-better AND errors don't blow up.

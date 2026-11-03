# Iter 6 — bg_reassign_guard sweep → STRONG signal: lower guard helps dense (monotonic)

Candidate: `LORR_SCHEDULER_BG_REASSIGN_GUARD` retune (knob, zero-code). The about-to-open Manhattan
guard gates reassignment of a not-yet-started task; default 6. This is the genuinely-unexplored
reassign-policy lever (its idea-agent crashed in Iter1). Sweep {3,6,9,12}, dense, p16×t1, 10k. guard=6
(test id 1) = current default = baseline. Raw: `iter6_guard_sweep.csv`.

## finished by bg_reassign_guard
| scenario | g3 | g6 (def) | g9 | g12 |
|---|--:|--:|--:|--:|
| rand-A | 12830 | 12187 | 12368 | 11606 |
| rand-B | 5562 | 5461 | 5367 | 5331 |
| rand-C | 20149 | 19911 | 19785 | 19527 |
| rand-D | 10642 | 10717 | 10377 | 10552 |
| room-A | 1517 | 1471 | 1405 | 1457 |
| room-B | 775 | 773 | 778 | 787 |
| maze-A | 405 | 398 | 395 | 413 |
| maze-B | 842 | 770 | 854 | 862 |
| **Σ8** | **52722** | 51688 | 51329 | 50535 |

Σ8 vs guard6: **g3 +2.00%**, g9 −0.69%, g12 −2.23%.

## Read: REAL signal (unlike sw) — lower guard → higher dense throughput
- **MONOTONIC dose-response:** g3 (52722) > g6 (51688) > g9 (51329) > g12 (50535). A perfect 4-point
  ordering under pure noise has p≈1/24≈4%. Strong evidence of a real effect, not a noise draw.
- **g3=52722 exceeds the ENTIRE historical default-config Σ8 range** (51499–52307 across iter0/DHM/
  refine/sw runs) → g3 is genuinely above default, not just a low g6 cell.
- Broad per-map help at g3 vs g6: rand-A +5.3%, maze-B +9.4%, room-A +3.1%, rand-B +1.8%, rand-C +1.2%
  (only rand-D −0.7%). Lower guard = MORE reassignment allowed → reassignment is the adopted +18% lever,
  loosening its about-to-open gate lets it re-home robots more freely → more finished.

## Plan
- **Iter 7 (launched):** extend DOWN `guard={0,1,2,3}` on dense — the trend is monotone-decreasing, so the
  peak may be below 3 (guard 0/1/2). Find the optimum.
- **Then fulfill-A gate** on the best guard: guard is GLOBAL, and a LOWER guard means more reassignment of
  about-to-open tasks → risk of more "task opened by other" schedule errors on the 10k-agent warehouse
  (fulfill-A already had 187 sched errors at guard=6). Adopt only if fulfill-A is neutral-or-better.
- This is the campaign's strongest candidate so far (monotonic, +2% dense, above historical range).

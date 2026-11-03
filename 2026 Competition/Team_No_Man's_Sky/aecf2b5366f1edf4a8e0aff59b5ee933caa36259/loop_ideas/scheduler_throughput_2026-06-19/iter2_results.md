# Iter 2 — results: LNS-refine pass grafted onto TOPK → NO WIN, parked default-off

Candidate: Ideas 8+9 — bounded LNS-style swap/replacement refine pass at end of TOPK `solve()`, behind
`LORR_TOPK_HUNGARIAN_REFINE_ITERS` (passes, default 0=off) + `LORR_TOPK_HUNGARIAN_REFINE_K` (worst per
pass, default 0=all), with abort-on-fresh (`request.refresh_signal`) + end_time bound. Code: 4 files,
+219 lines, default-off byte-identical (verified: `get_schedule()` returns `desires`; refine mutates
`desires`/`task_to_robot`/`cur_score` via add/remove; refine() not called when refine_iters=0).
**Build succeeded on remote → the change compiles.** Raw: `iter2_refine_sweep.csv`.

Sweep `REFINE_ITERS={0,5,20,50}` (refine_k=0=all-worst), dense, p16×t1, 10k, real delay. test id 0..3.

## finished by REFINE_ITERS
| scenario | it0 | it5 | it20 | it50 |
|---|--:|--:|--:|--:|
| maze-A | 408 | 398 | 398 | 398 |
| maze-B | 768 | 761 | 809 | 767 |
| room-A | 1437 | 1464 | 1461 | 1471 |
| room-B | 766 | 808 | 771 | 797 |
| rand-A | 12699 | 12389 | 12715 | 12227 |
| rand-B | 5468 | 5519 | 5515 | 5471 |
| rand-C | 19863 | 19812 | 19942 | 20047 |
| rand-D | 10786 | 10739 | 10698 | 10738 |
| **Σ8** | **52195** | 51890 | **52309** | 51916 |

Σ8 vs it0: it5 −0.58%, **it20 +0.22%**, it50 −0.53% — all within the ~2.5% between-run noise band.

## Verdict: NO WIN → park default-off (refine_iters=0 stays default; no regression, code reversible)
- No REFINE_ITERS value moves Σ8 beyond noise. Per-map signals are mixed and within each map's noise:
  room-A +1.7–2.4% (consistent but room-A is 2.75% of Σ8 and room noise ~2.5%); rand-A noisy −2.4/−3.7%
  (non-monotonic → noise); rand-C/B flat; rand-D slightly −. The hoped maze-B +12% (LNS parity) did NOT
  reproduce cleanly — it20 +5.3% (768→809) sits inside maze-B's ±7% async-timing noise band (763–876).
- **Root reason (by code):** TOPK Hungarian already computes a near-optimal min-SUM matching over the
  top-K matrix; a post-solve local search finds little to improve. LNS's maze-B edge therefore is NOT
  from local search per se (likely its objective / cross-window persistent warm-start, which is
  forbidden to graft — see §7 no-warm-start). Grafting the search alone doesn't transfer the gain.
- Kept as a verified, default-off, reversible feature (useful infra for future objective experiments);
  not adopted. Do not re-run plain refine for throughput without changing what it optimizes.

## Methodology
Confirmed again: maze/room high async-timing noise (maze-B 14%, room ~4%); read conclusions off rand
maps + Σ8. it0 is the within-run baseline. Single run sufficient to reject (no aggregate signal; a 3-run
median would not lift a flat Σ8 to a >2.5% win).

## Next (Iter 3): source_weight sweep — zero-risk knob, verify the core distance heuristic is tuned.
The reassign-policy idea lens failed (API socket) in Iter1 fan-out → reassign sub-params remain the main
unexplored area; revisit after confirming sw.

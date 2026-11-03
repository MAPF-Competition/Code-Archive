# Iter 8 — fulfill-A guard gate → guard=3 REGRESSES fulfill (global reject) → pursue RANDOM-gate

Gate: `LORR_SCHEDULER_BG_REASSIGN_GUARD={6,3}` on fulfill-A (p1×t16, 10k). Raw: `iter8_fulfillA_guard.csv`.
| guard | fulfill-A finished | throughput | sched errors | exit |
|---|--:|--:|--:|--:|
| 6 (default) | 19667 | 1.967 | 230 | 0 |
| 3 (dense-winner) | 19467 | 1.947 | **2063** | 0 |

**guard=3 on fulfill-A: −1.02% finished AND 9× schedule errors (2063 vs 230).** Confirms the hypothesis:
on the 10k-agent warehouse, the low guard lets the scheduler reassign about-to-open tasks en masse →
the LoRR validator rejects them ("task opened by other") → wasted planning → throughput drops.

## Verdict: guard=3 is NOT viable as a GLOBAL default (dense +2.2% but fulfill −1% + error blowup)
Classic dense↔fulfill tension. BUT the dense win is real and the regression is confined to the
high-agent warehouse → this is exactly the case for the project's sanctioned **`*_RANDOM_ONLY` map-gate**
(CLAUDE.md: "эффекты с map-split гейчу по типу карты паттерном *_RANDOM_ONLY"; cf. DHM_RANDOM_ONLY,
LORR_EPIBTX_DIST_COMPRESS_RANDOM_ONLY).

## Plan: RANDOM-gated lower guard (Iter 9)
Add `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM` (uint, default 0 = disabled → global guard everywhere =
byte-identical). When >0 AND map_type==RANDOM, use it instead of the global guard. To ship the win:
global guard stays 6 (protects fulfill/iron/warehouse), guard_random=3 on RANDOM maps (rand-A/B/C/D).
- Expected: Σrand4 +~1.9% (Iter6 within-run rand g3 vs g6: rand-A +5.3%, rand-B +1.8%, rand-C +1.2%,
  rand-D −0.7% → Σrand4 +1.88%), maze/room/fulfill unchanged (guard=6). No fulfill regression by construction.
- Note: this captures only the RANDOM-map portion of the dense +2.2% (room-A +3.1% / maze-B +9.4% are
  left at guard=6 — they're small-volume and noisy anyway). rand-A is the big, if noisy, contributor.
- Verify: dense with guard_random=3 (confirm rand gain, maze/room flat) + fulfill (confirm byte-identical).

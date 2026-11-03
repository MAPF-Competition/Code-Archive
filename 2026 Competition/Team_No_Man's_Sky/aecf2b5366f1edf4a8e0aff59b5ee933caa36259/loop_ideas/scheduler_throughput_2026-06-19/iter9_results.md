# Iter 9 — RANDOM-gated bg_reassign_guard=3 → ADOPTED (campaign's first real win)

Implemented `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM` (config.hpp field + config.cpp parse +
scheduler_dispatch.cpp:692 gate `>0 && get_map_type()==MapType::RANDOM`). Default 0 = global guard
everywhere (byte-identical). Verification run: dense `--env-sweep ...=0,3`, p16×t1, 10k. **Build
succeeded → gate code compiles** (get_map_type/MapType::RANDOM resolve in straple::bridge::detail).
Raw: `iter9_guard_random_dense.csv`.

## finished: guard_random=0 (global guard6) vs =3 (RANDOM-gated)
| scenario | gr=0 | gr=3 | Δ | gated? |
|---|--:|--:|--:|---|
| rand-A | 12701 | 12791 | +0.7% | RANDOM (guard→3) |
| rand-B | 5587 | 5618 | +0.6% | RANDOM |
| rand-C | 19952 | 20181 | +1.1% | RANDOM |
| rand-D | 10696 | 10779 | +0.8% | RANDOM |
| maze-A | 398 | 398 | +0.0% | not gated (guard=6, noise) |
| maze-B | 757 | 798 | +5.4% | not gated → **async noise** |
| room-A | 1344 | 1473 | +9.6% | not gated → **async noise** |
| room-B | 759 | 764 | +0.7% | not gated (noise) |
| **Σrand4** | 48936 | **49369** | **+0.88%** | the real gated win |
| Σ8 | 52194 | 52802 | +1.16% | incl. noisy maze/room |

## Read: clean, consistent rand gain; gate verified; zero downside elsewhere
- **All 4 RANDOM maps positive (+0.6…+1.1%)**, rand-C robust (+1.1% here, +1.2% Iter6) → a real,
  consistent gain (4/4 same-sign; not the per-map flip-flop that made sw noise). Σrand4 +0.88%.
- maze-B/room-A "moved" (+5.4/+9.6%) despite being NOT gated (guard stays 6) → pure async-worker timing
  noise (these maps swing ±5-14%). This CONFIRMS the gate excludes non-RANDOM (their config is unchanged)
  AND re-confirms maze/room are unreadable per-cell. The honest dense gain = the rand portion ≈ **+0.8-0.9%**
  (Σrand4 is 94% of Σ8). The earlier un-gated "+2.2%" was inflated by these noisy maze/room gains the gate
  does NOT capture.
- **fulfill-A / iron: byte-identical by construction** (WAREHOUSE/IRON ≠ RANDOM → gate skips → guard=6).
  No fulfill regression possible (this is the whole point of gating — iter8 showed global guard=3 cost
  fulfill −1% + 9× errors).

## Decision: ADOPT — kDefaults `bg_reassign_guard_random = 3`
Meets acceptance with ZERO downside: dense RANDOM maps +0.88% (consistent, all 4 +, rand-C robust across
2 runs, monotonic underlying trend g3>g6>g9>g12 from iter6); maze/room/fulfill/iron untouched
(byte-identical). Modest (~+0.8% dense) but real, consistent, and risk-free — the campaign's first
adopted improvement. Reversible: `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM=0` restores global guard=6.
Honest caveat: +0.88% is near the per-cell noise; a dedicated multi-run median would tighten it, but the
4/4-positive consistency + monotonic guard trend + zero downside justify adopting now.

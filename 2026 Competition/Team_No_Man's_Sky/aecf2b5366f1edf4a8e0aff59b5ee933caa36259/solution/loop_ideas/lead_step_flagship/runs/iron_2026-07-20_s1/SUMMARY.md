# iron LEAD X-свип — сэмпл 1 (2026-07-20). Флагман STEP, ac=3, p1×t30 серийно, SMART, 10k, real delay.
| X | finished | thr | node_miss | pos | dir | block_ms | статус |
|--:|--:|--:|--:|--:|--:|--:|--|
| 0 SYNC | 2135 | 0.21 | — | — | — | — | structural коллапс (forward-roll нужен, НЕ freeze) |
| 1 | 2551 | 0.26 | 0.1% | 0.1% | 0.1% | 71 | structural коллапс (block здоров, план валиден но congested) |
| 2 | 22332 | 2.23 | 0.3% | 0.3% | 0.0% | 58 | ПИК, здоров |
| 3 STEP | 6111 | 0.61 | 33.2% | 24.8% | 8.4% | 113 | ЗАМЁРЗ (dead-tick, block>move_tl) |
s1: X=2 оптимум (22332). STEP мёрз (node_miss 33%). X=0,1 structural (iron нужен forward-roll de-congest).
Как fulfill-B/bos: STEP freeze + mid-X (тут X=2) стабилен. Ждёт s2 (X=2,3 — подтвердить X2 стабилен + X3 freeze).

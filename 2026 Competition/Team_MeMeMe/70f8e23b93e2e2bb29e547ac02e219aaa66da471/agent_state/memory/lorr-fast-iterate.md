---
name: lorr-fast-iterate
description: "User (13 Jul) iteration-speed protocol for RUN 9+ : compress each experiment to UNDER 1 HOUR and iterate fast on a small fast-core benchmark; do NOT cut big maps entirely (unscientific) — keep a few. RULE: if >3 consecutive cycles show NO improvement, ADD more maps (broaden coverage) and continue."
metadata: 
  node_type: memory
  type: feedback
  originSessionId: 47d8e9f0-654b-42d5-a82f-555261e2a749
---

User (13 Jul), RUN 9 iteration was too slow (~1.5 h/experiment because big maps GAME/orz900d 3653
agents + IRON dominate wall-clock at jobs=1): **"我们这样iterate 起来太慢了 但是全砍大图也不是
很科学。我们先尝试把实验时间压缩到1个小时内 然后去进行迭代。如果超过3代没有提升 我们就
加点地图，这么搞。"**

**Why:** executor effects are small and need clean signal, but a full diverse suite with big maps is
too slow to iterate on. Cutting big maps entirely is unscientific (competition scores on 7 maps incl
Boston/Fulfilment/orz900d/Iron). So: fast-core for speed, expand coverage only when progress stalls.

**How to apply (the protocol):**
1. **Sub-1-hour experiments.** Build a small FAST-CORE benchmark that a full test (2 arms × 2-3 draws +
   error gate) finishes in <60 min. Levers: (a) use jobs=2-3 parallel (memory-safe on moderate maps like
   CITY/Boston 256²; NOT on GAME/IRON), (b) keep the core mostly SIGNAL-BEARING moderate maps (CITY = the
   found signal family: ~200 tasks, 2-3% noise, has intersections+flow for both E1/E2), (c) 1500 steps,
   (d) run the slow IRON-07 error-regression ONCE per cycle (errors ~deterministic, no multi-draw needed),
   not in every draw.
2. **Keep SOME big-map coverage** — don't go all-CITY. Include 1-2 big/other-family instances in the core
   or a light confirmation pass, for scientific validity.
3. **STALL RULE: if >3 consecutive cycles show NO promotable improvement, ADD maps** from the expansion
   pool (GAME/orz, WAREHOUSE, MAZE, ROOM, IRON, more CITY/RANDOM — at flow-limited densities, not the
   gridlocking counter=10/high-team configs) and keep iterating. Broaden the search before concluding a
   ceiling.

Fast-core (RUN 9, as of 13 Jul): CITY-03/21/26 native (E1/flow) + their -md moderate-delay variants
(pDelay 1%, E2) + RANDOM-06-c10off (E1's clean converter) + IRON-07 (error gate, 1 draw). Signal-bearing
regime = MODERATE density / HIGH flow (see [[lorr-run9-execution]] benchmark crisis: extreme configs
gridlock or explode variance). Pairs with [[lorr-no-approval-needed]] + [[lorr-cost-no-concern]].

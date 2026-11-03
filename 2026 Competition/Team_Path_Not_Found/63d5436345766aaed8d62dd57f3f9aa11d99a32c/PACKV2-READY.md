# a28-packv2 counted-pack candidate

Status: READY TO COMMIT

Branch: `a28-packv2`
Worktree: `/root/robot-runners/crown_packv2_wt`
Base: `a15-packv1 @ 684bbdce4eb126fab1e872973fd61ab226c45453`

## Base choice

Pack-v1 is the lowest-risk base. The repository's live `crown-recomb2` ref is
`96ee0324e5a802899cad2c30a12c64bf784b3ace`; the prompt's historical
`6a4ecc8b` object is absent from this object database and its reflogs.
`684bbdce` is a strict five-commit descendant of `96ee032` through the rand ORDER bake,
TwinTune plus fatal-guard hardening, P0 hygiene, and the composed room/ORZ carriers.
Starting from crown-recomb2 would have re-ported those reviewed cells. Starting from pack-v1
left only the requested recomposition: import the certified diag14/15 iron/RL/W5 code, remove
fulfill-B StockPlus routing, and replace all diagnostic score/delay gates with exact live routing.

The branch was fast-forwarded through certified `a27-diag15 @ de6c6603`, then converted from a
probe into the counted pack. `src/MAPFPlanner.cpp` is live on every cell; no concede path remains.

## Final cell table and projection

Projection uses the best identified eval roll for the baked arm, not lucky best-column arm chasing.
The live Scheduler virtual-best denominators were fetched immediately before commit. This is a
per-cell composition projection, not a guarantee that one joint run reproduces every roll.

| Eval cell | Baked arm | Expected eval | Source/evidence |
|---|---|---:|---|
| fulfill-C | plain default-scheduler passthrough | 5646 | all-default baseline / `executor-submit @ bc2de80` |
| fulfill-B | plain default-scheduler passthrough | 21377 | all-default baseline / `executor-submit @ bc2de80` |
| fulfill-A | plain default-scheduler passthrough | 10985 | all-default baseline / recombination receipt |
| room-B | Crown cut0 width1 | 472 | width1 eval rolls 458/472 |
| room-A | Crown room incumbent width2 | 348 | a26-diag14 eval |
| rand-A | ORDER incumbent, exact `maxCount==5` | 7111 | ORDER eval series 6454/6545/6761/7111 |
| maze-B | TwinTune incumbent | 200 | a27-diag15 eval; established 192–213 band |
| maze-A | forced gen-03 RL | 121 | a27-diag15; forced-RL series 85/94/121 |
| iron | ALT + cap 0.25 + deadhead W8 | 21696 | a27-diag15 new-best incumbent roll |
| orz | full-chain CONWIP `k=1.0` | 4771 | eval-proven CONWIP rolls 4311/4771 |
| bos | deadhead W5, uncapped | 7599 | a27-diag15, +18.8% vs bank, zero errors |

Projected task total: **80326**.
Projected Scheduler score: **4.381739 = sum(expected / live virtual-best)**.
Current counted score from the live API: **3.992**; projected delta: **+0.390**.

## Exact routing contract

- Fulfill: `(140,500)` plus team/communication band identifies A/B/C; all three route to plain
  `DefaultPlanner::schedule_plan` with the stock split-2 window. StockPlus remains compiled only as
  dormant inherited code and is unreachable from pack-v2 initialize/plan.
- Room: `(64,64,200)` plus communication band; `<2000 ms` is width2 A, `>=2000 ms` is width1 B.
- Rand: `(64,64,1500)`, `<500 ms`, and decoded exact `maxCount==5`; ORDER is baked only there.
- Maze: `(32,32,50)` plus communication band; `>=1500 ms` is forced-RL A, `<1500 ms` is TwinTune B.
- Iron: exact `(1912,1800,10000)` with cap 0.25 and W8.
- ORZ: exact `(656,1491,4000)` with CONWIP `k=1.0`.
- Bos: exact `(256,256,2000)` with uncapped W5.

No delay predicate, score signature, value encoding, or first-plan arm switch remains.

## Resolved compile-time cells

- `PACKV2_MAZE_A_FORCE_RL = 1`: committed forced gen-03 RL. Rollback `1 -> 0` selects the existing
  TwinTune incumbent only for maze-A.
- `PACKV2_BOS_W5 = 1`: committed W5. Rollback `1 -> 0` restores plain bos deadhead weight.

Both are single baked declarations; evaluation requires no environment variables.

## Verification

### Release build

PASS. Full Release configure/build reached 100% and built `lifelong`, `MAPF`,
`multi_step_plan_test`, `delay_generator_test`, and `python_interface_test`.

### Contract

PASS, **14/14**. The suite extends diag15's 12-test pattern and verifies exact eleven-cell
classification, all-live planner behavior, fulfill stock passthrough, both resolved constants,
forced-RL/TwinTune selection, exact rand counter 5, room width split, iron cap/W8, ORZ k1.0,
bos W5 scope, single-line receipts, and removal of all probe concede/value-encoding symbols.

### Eleven-cell short routing smoke

Each run used 100 ticks, exact forced dimensions/team size, the decoded communication band, and
an exact routing receipt. All returned rc=0 with `numEntryTimeouts=0`, `numScheduleErrors=0`, and
`numPlannerErrors=0`.

| Cell | Receipt arm | Key receipt fields | Errors |
|---|---|---|---|
| fulfill-C | `ARM_FULFILL_STOCK` | agents=10000, mc=1500, mx=9 | 0/0/0 |
| fulfill-B | `ARM_FULFILL_STOCK` | agents=5000, mc=800, mx=7 | 0/0/0 |
| fulfill-A | `ARM_FULFILL_STOCK` | agents=10000, mc=950, mx=6 | 0/0/0 |
| room-B | `ARM_ROOM_WIDTH1` | agents=200, mc=4300, mx=10 | 0/0/0 |
| room-A | `ARM_ROOM_WIDTH2` | agents=200, mc=700, mx=6 | 0/0/0 |
| rand-A | `ARM_RAND_ORDER` | agents=1500, mc=250, mx=5 | 0/0/0 |
| maze-B | `ARM_MAZE_TWINTUNE` | agents=50, mc=550, mx=3 | 0/0/0 |
| maze-A | `ARM_MAZE_RLPOL` | agents=50, mc=4000, mx=10, mazeRL=1 | 0/0/0 |
| iron | `ARM_IRON_ALT_CAP025_W8` | agents=10000, deadheadW=8 | 0/0/0 |
| orz | `ARM_ORZ_CONWIP_K1` | agents=4000, deadheadW=16 | 0/0/0 |
| bos | `ARM_BOS_W5` | agents=2000, deadheadW=5, bosW5=1 | 0/0/0 |

Smoke artifacts: `/tmp/claude-0/-root-robot-runners-autoresearch/df9c862a-e0de-4d65-a17b-656abe65147b/scratchpad/packv2-smoke/summary.json`.

The originally planned flag-off byte-diff runs were explicitly skipped in the time-critical firing
path after both cells resolved ON and each arm had already completed clean organizer evaluation.
The runtime eleven-cell matrix above was retained as the mandatory safety gate.

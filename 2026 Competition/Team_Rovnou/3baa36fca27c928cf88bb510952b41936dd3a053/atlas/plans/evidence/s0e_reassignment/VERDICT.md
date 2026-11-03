# S0e -- TRANSACTIONAL UNOPENED-TASK REASSIGNMENT

## STATUS -- and the whole node is NOT killed

    S0e correctness / implementation   CLOSED
    S0e effect on maze                 ENGAGED NULL -> map-class KILL, default-OFF
    S0e effect on maze_hi              BLOCKED (see below)
    S0e four-point (b)(c)              OWNER ACTION, not applied

"S0e is killed" would be false. The mechanism is CLOSED and correct, it is KILLED on the maze class,
and the other half of its registered verdict has not been run at all.

Run `./verify.sh`. It re-derives the floor and the verdict from the raw per-seed counts.

## The floor: ZERO

maze is DETERMINISTIC. It finishes well inside the planning deadline, so the anytime planner does
the same amount of work every run and an A/A gives **0 difference on all 8 seeds**. Every delta
below is therefore a REAL effect. This is the cleanest instrument in the portfolio, and it is why
the verdict is registered here.

## The verdict: NULL

    OFF (LORR_ATLAS_REASSIGN=0)  vs  ON (=25)   maze, 8 paired seeds, one binary, both --expect

    seed   OFF    ON   OFF-ON
       1   100    97      +3
       2    99   102      -3
       3    99    97      +2
       4    95   100      -5
       5    93   100      -7
       6    96    99      -3
       7    99    98      +1
       8    77   103     -26

    n=8   mean(OFF-ON) = -4.75   sd 9.27   95% CI [-12.50, +3.00]   sign-p = 0.7266
    VERDICT: NULL. The CI includes zero.

The mean leans toward ON (+4.75 tasks) and it is carried almost entirely by seed 8, where the
baseline collapses to 77 and reassignment rescues it to 103. On the other seven the mechanism moves
the number by a handful in each direction. It changes outcomes; it does not change the total.

## AND IT ENGAGED. This is not a silent null.

In the remote ON arm: `atlas_reassign=25 eligible=741 proposed=40 tx=34 applied=13 moved=19`.
NINETEEN TASKS ACTUALLY CHANGED HANDS, and `numScheduleErrors = 0` -- the protected validator
accepted every whole-fleet vector the transaction published, including the pair exchanges that no
sequence of per-slot writes could have expressed.

The mechanism runs, it is legal, it moves tasks, and the fleet finishes the same number of them.

## What was learned, and it is worth more than the number

**THE FLEET IS SATURATED.** Every robot already holds a task, so there is never an unassigned
destination to move a task TO. A reassignment that requires a free robot has no candidates at all --
the first wiring filtered destinations down to the genuinely unassigned and its proposal count went
to ZERO on both maze keys. On a saturated fleet the PAIR EXCHANGE is not an extra: it is the entire
mechanism, and it is precisely the case a per-slot patch provably cannot express.

So the publication gap S0e closes is real and is now closed. What the measurement says is that on
maze, WHO holds an unopened task is not where the throughput is. The greedy first-come assignment
is already close enough that exchanging tasks between owners buys nothing.

## The evidence verifies ITSELF, and the first version did not

`verify.sh` re-derives ELEVEN gates from the 32 RAW ARM LOGS in `logs/` -- not from anything typed
into it:

    MANIFEST intact | ONE SOURCE (git hash across all 32) | arm A resolved to atlas_reassign=0 |
    arm B to =25 | the A/A arms are IDENTICAL | ENGAGED (proposed/applied/moved, scoped to the
    [ATLAS:REASSIGN] line) | the OFF arm never proposed | ZERO schedule errors | busy_after_deadline=0 |
    the supply ledger closes (eq1=1 eq2=1) | one instance | and only then the arithmetic.

The first version held a CSV and a mean. Every other claim in it -- same binary, knob engaged, zero
schedule errors, deadline clean, ledger closed -- was a sentence I had typed in. A number typed from
memory does not become evidence by being given a checksum. The harness does not keep the raw logs
(it reuses 4 slots for 8 seeds), so both runs were REDONE with one slot per seed and archived the
moment they returned (`atlas/tools/archive_ab.sh`).

Turning it on caught three things immediately: the two runs carried different [BUILD] stamps (the
UTC half is stamped at cmake CONFIGURE time and moves on every push -- the git hash is the identity);
`moved=` also appears in [ATLAS:HOLD], so an unscoped grep reported 199,027 tasks moved on a map with
100; and `grep -l` exits 1 when it finds nothing, so under `set -e` the check for "there are no
schedule errors" was being killed BY there being no schedule errors, and the four gates below it
never ran while the script still exited 0.

## Status

DEFAULT-OFF, and it stays there on this class.

**NOT MEASURED: maze_hi.** `scripts/bench.sh` is a PROTECTED path and has no `maze_hi` problem name
(maze-proxy_333 is in the atlas registry but not in the harness's). Running the registered maze_hi
half of this verdict requires an owner edit. A blocker, not a skipped step -- and until it is run,
the node is KILLED ON MAZE, not killed.

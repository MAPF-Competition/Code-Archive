#pragma once
// Runtime logging switches for LORR26 submission.
// Read once from the environment on first access; thereafter zero-cost.
// All flags default to FALSE when the env var is unset or not "1".
namespace LogFlags {
    // Controls: output.json "guidePaths" field + stderr "[STAGED]", "[STAGED-Q]", "[STAGED-SIZE]" lines.
    bool plan();

    // Controls: stderr "[TPG:INIT|PUSH|POP]" headers + "[TPG]" full snapshots.
    bool tpg();

    // Controls: stderr "[EPIBT-BUILD]", "[EPIBT-DIAG]", "[POST-SALNS]",
    //           "[SKIP-PASS]", FREEZE dumps.
    bool debug();

    // Forces evaluation of all three flags (priming the static cache) and
    // emits exactly one self-describing line to stderr:
    //     [LOG-FLAGS] plan=<0|1> tpg=<0|1> debug=<0|1>
    // Unconditional — fires once per process regardless of flag values so that
    // captured stderr is self-documenting (a later reader can tell whether a
    // quiet run was quiet because flags were OFF or because the events never
    // fired). Call this exactly once, early, from a non-protected entrypoint
    // (e.g. MAPFPlanner::initialize).
    void init_and_log();
}

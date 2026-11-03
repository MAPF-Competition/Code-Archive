// RED -- [ATLAS:SCHED] skipped_build IS A SUM OF FOUR REASONS AND THE LINE NAMES NONE OF THEM.
// Framework-FREE: stdlib + atlas headers only.
//
// A 3000-tick maze run printed:
//
//   [ATLAS:SCHED] cycles=301 patch_entries=296 applied=296 skipped_stale=0
//                 skipped_live_dup=0 skipped_build=3931 conserved=1
//
// Every protected gate is green in that line. numScheduleErrors=0, skipped_stale=0,
// skipped_live_dup=0 -- the framework's validator rejected NOTHING. And meanwhile agent 12 sat
// unassigned for 178 ticks (18 planning windows) at (24,2) with 26 revealed, unheld tasks in the
// pool, the nearest one 6 cells away, in a maze whose 666 free cells are ONE connected component.
// Across the run, 2894 of 3000 ticks had BOTH an idle robot AND an unheld task: 13,102 wasted
// robot-ticks, 10.92% of the fleet-episode. The loss never reaches a protected gate, which is
// exactly why every gate is green while a tenth of the fleet burns.
//
// The whole account of that loss is inside `skipped_build`, and `skipped_build` is
// `patch.skips().size()` -- four different defects with four different owners, added together
// (framework_bridge_entry.cpp:1326). A gate that names no owner is not a gate. You cannot fix what
// the number will not tell you, and you cannot prove a fix engaged: if the fill-only candidate set
// were repaired tomorrow, this line would print a smaller integer and could not say WHICH failure
// stopped.
//
// So the four print, and they must CLOSE: skipped_build == the sum of the four, with ZERO
// tolerance. The derived-sum shape is deliberate -- there is no independent `skipped_build` counter
// left to drift away from its parts.
//
// The fixture below is the maze tick-2009 shape, reduced. It is not an illustration: it is the
// defect, and it is asserted as such at the bottom of this file.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "schedule/ownership_ledger.h"
#include "schedule/schedule_patch.h"
#include "telemetry/sched_line.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::OwnershipLedger;
using atlas::SchedCounters;
using atlas::SchedulePatch;
using atlas::TaskSnapshot;

long long field(const std::string& s, const char* key) {
    const std::string k = std::string(" ") + key + "=";
    const std::size_t at = s.find(k);
    if (at == std::string::npos) return -1;
    return std::strtoll(s.c_str() + at + k.size(), nullptr, 10);
}

bool has(const std::string& s, const std::string& what) {
    return s.find(what) != std::string::npos;
}

std::string render(const SchedCounters& c) {
    char buf[1024];
    const int written = atlas::format_sched_line(buf, sizeof(buf), c);
    check(written > 0, "the line must fit its buffer and report how much it wrote");
    check(written == static_cast<int>(std::strlen(buf)), "the return is the length it wrote");
    return std::string(buf);
}

// THE MAZE TICK-2009 SHAPE. Six robots, four tasks, one greedy proposal vector -- built so that
// build() yields EXACTLY ONE of each of the four skip reasons, plus one applied entry, plus one
// locked robot that must produce no record at all.
//
//   r0  free, unassigned, proposed t100 (Available)          -> ENTRY (applied)
//   r1  free, unassigned, proposed t200 (Tentative, r3's)    -> TaskUnavailable   <-- agent 12
//   r2  free, unassigned, proposed t100 (r0 claimed it)      -> DuplicateClaim
//   r3  free but tentatively holds t200                      -> AlreadyAssigned   <-- agent 27
//   r4  free, unassigned, greedy proposed -1                 -> NoProposal
//   r5  LOCKED on t300 (opened)                              -> no record: out of scope
//
// t101 is Available and unclaimed throughout. r1 could have had it. That is the point.
struct Fixture {
    std::vector<TaskSnapshot> tasks;
    std::vector<int> current;    // the accepted schedule the observation captured
    std::vector<int> proposed;   // GreedyScheduler's output
    static constexpr int kRobots = 6;

    Fixture()
        : tasks{
              TaskSnapshot(100, /*reveal=*/0, /*assigned=*/-1, /*next_errand=*/0, {10}),
              TaskSnapshot(101, /*reveal=*/0, /*assigned=*/-1, /*next_errand=*/0, {11}),
              TaskSnapshot(200, /*reveal=*/0, /*assigned=*/3, /*next_errand=*/0, {20}),
              TaskSnapshot(300, /*reveal=*/0, /*assigned=*/5, /*next_errand=*/1, {30, 31}),
          },
          current{-1, -1, -1, 200, -1, 300},
          proposed{100, 200, 100, 200, -1, 300} {}

    OwnershipLedger ledger() const {
        return OwnershipLedger::reconstruct(kRobots, current, tasks);
    }
    SchedulePatch patch() const {
        return SchedulePatch::build(proposed, ledger(), tasks, current, /*generation=*/7);
    }
};

void test_the_ledger_is_the_one_the_fixture_claims() {
    const Fixture f;
    const OwnershipLedger L = f.ledger();
    check(L.consistent(), "the observation is well-formed: this is a WORKING scheduler failing");
    check(L.robot_is_free(3), "r3 holds an UNOPENED task, so the ledger calls it FREE");
    check(!L.robot_is_free(5), "r5 has OPENED t300 and is locked to it");
    check(L.available_task_indices().size() == 3,
          "and the candidate pool is Available UNION Tentative -- t100, t101, AND r3's t200. That "
          "union is the defect: the greedy optimises over a set the publisher cannot publish "
          "(ownership_ledger.cpp:138 vs schedule_patch.cpp:61)");
}

void test_the_line_names_every_skip_reason() {
    const Fixture f;
    SchedCounters c;
    c.fold(f.patch(), /*applied=*/1, /*skipped_stale=*/0, /*skipped_live_dup=*/0,
           /*ledger_consistent=*/f.ledger().consistent());
    const std::string s = render(c);

    check(field(s, "skip_no_proposal_n") == 1, "skip_no_proposal_n: the greedy dead-ended (r4)");
    check(field(s, "skip_already_assigned_n") == 1,
          "skip_already_assigned_n: r3 already holds a tentative task, so its proposal is thrown "
          "away -- AFTER the greedy's claimed[] already consumed a task on its behalf. A proposal "
          "that can never be published still eats a task that could have been");
    check(field(s, "skip_task_unavailable_n") == 1,
          "skip_task_unavailable_n: r1 was proposed a task ANOTHER ROBOT tentatively holds, and "
          "the publisher can only publish Available. THIS IS AGENT 12. It is not counted anywhere "
          "today and it is the whole reason 26 tasks sat next to an idle robot for 178 ticks");
    check(field(s, "skip_duplicate_claim_n") == 1,
          "skip_duplicate_claim_n: r2 was proposed the task r0 already claimed");
    check(field(s, "ledger_inconsistent_n") == 0,
          "and the observation ledger closed, so nothing here is explained by a corrupt snapshot");
}

void test_skipped_build_closes_over_its_four_parts_with_zero_tolerance() {
    const Fixture f;
    SchedCounters c;
    c.fold(f.patch(), 1, 0, 0, /*ledger_consistent=*/true);
    const std::string s = render(c);

    const long long parts = field(s, "skip_no_proposal_n") + field(s, "skip_already_assigned_n") +
                            field(s, "skip_task_unavailable_n") + field(s, "skip_duplicate_claim_n");
    check(field(s, "skipped_build") == parts,
          "SKIPPED_BUILD IS THE SUM OF ITS FOUR REASONS, EXACTLY. Not approximately, not to three "
          "decimals: a ledger whose parts do not sum to its whole is not a ledger");
    check(field(s, "skipped_build") == 4,
          "and the fixture's six robots produce four skips -- one of each kind");
}

void test_a_locked_robot_produces_no_record_so_the_line_accounts_for_the_free_ones() {
    const Fixture f;
    SchedCounters c;
    c.fold(f.patch(), /*applied=*/1, 0, 0, true);
    const std::string s = render(c);

    check(field(s, "patch_entries") == 1, "one entry: r0 -> t100");
    check(field(s, "patch_entries") + field(s, "skipped_build") == 5,
          "ENTRIES + BUILD-SKIPS == THE FREE ROBOTS (5 of 6; r5 is locked and out of scope). If "
          "this does not hold, a free robot was dispositioned by nobody and the line is hiding it");
}

void test_the_counters_accumulate_across_cycles() {
    const Fixture f;
    SchedCounters c;
    for (int cycle = 0; cycle < 3; ++cycle) {
        c.fold(f.patch(), 1, 0, 0, true);
    }
    const std::string s = render(c);
    check(field(s, "cycles") == 3, "cycles");
    check(field(s, "skip_task_unavailable_n") == 3,
          "and the SAME robot is proposed the SAME unpublishable task EVERY window. That is not a "
          "transient: as long as r3 holds t200 and t200's ETA beats every Available task's, r1 "
          "re-proposes t200 forever and is dropped forever. Agent 12 was freed at tick 2080 only "
          "because other robots PUSHED it to a new cell and its ETA table changed. The scheduler "
          "never rescued it");
    check(field(s, "skipped_build") == 12, "and the build-skips accumulate with them");
}

void test_an_inconsistent_observation_is_counted_separately() {
    // Two robots' accepted schedules claim the SAME task id: the ledger cannot resolve an owner.
    // GreedyScheduler falls back to a locks-only schedule on this, leaving every free robot at -1
    // -- a completely different failure from the one above, and today they are the same number.
    std::vector<TaskSnapshot> tasks{
        TaskSnapshot(100, 0, /*assigned=*/-1, 0, {10}),
    };
    const std::vector<int> current{100, 100};  // r0 and r1 both claim t100
    const OwnershipLedger L = OwnershipLedger::reconstruct(2, current, tasks);
    check(!L.consistent(), "the fixture must actually be inconsistent, or it proves nothing");

    SchedCounters c;
    c.fold(SchedulePatch::build({-1, -1}, L, tasks, current, 1), 0, 0, 0,
           /*ledger_consistent=*/L.consistent());
    const std::string s = render(c);
    check(field(s, "ledger_inconsistent_n") == 1,
          "a window whose observation did not close is its OWN accounting line. Folding it into "
          "skipped_build would let a corrupt snapshot and a mis-aimed greedy look identical");
}

void test_the_existing_fields_are_byte_unchanged_so_no_evidence_row_breaks() {
    SchedCounters c;
    const std::string s = render(c);
    // The tag is unchanged and every k=v field is unchanged; `owner=planner` is added in front of
    // them. SchedCounters is written only inside controller_schedule, on the planner thread -- and
    // the FINAL [ATLAS:SCHED] is emitted from the exit hook on MAIN, which is safe only because the
    // hook waits on the quiesce barrier first. A reader should not have to know that to know whose
    // numbers these are.
    check(s.rfind("[ATLAS:SCHED] owner=planner cycles=", 0) == 0,
          "the line names its owner, then starts the way every committed evidence row expects");
    for (const char* k : {" patch_entries=", " applied=", " skipped_stale=", " skipped_live_dup=",
                          " skipped_build=", " conserved="}) {
        check(has(s, k), k);
    }
    check(field(s, "conserved") == 1, "and a fresh ledger is conserved");
}

}  // namespace

int main() {
    test_the_ledger_is_the_one_the_fixture_claims();
    test_the_line_names_every_skip_reason();
    test_skipped_build_closes_over_its_four_parts_with_zero_tolerance();
    test_a_locked_robot_produces_no_record_so_the_line_accounts_for_the_free_ones();
    test_the_counters_accumulate_across_cycles();
    test_an_inconsistent_observation_is_counted_separately();
    test_the_existing_fields_are_byte_unchanged_so_no_evidence_row_breaks();

    if (failures != 0) {
        std::printf("sched_line_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("sched_line_test: OK\n");
    return 0;
}

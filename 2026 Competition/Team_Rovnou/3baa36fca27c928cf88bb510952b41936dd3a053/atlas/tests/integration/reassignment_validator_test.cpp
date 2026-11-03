// S0e integration -- the transaction against the REAL PROTECTED VALIDATOR.
//
// The System Under Test is the PRISTINE, unmodified protected TaskManager
// (atlas/tests/pristine/src/TaskManager.cpp). Its `validate_task_assignment` is the ground truth
// for a schedule error, and a schedule error invalidates every number a run produces. Everything
// S0e claims about legality is a claim about THAT function, so this is where the claim is tested.
//
// The INCUMBENT planner is a contract differential ORACLE here and nothing else: the protected
// validator's rules are the oracle. Atlas includes none of its headers and takes no runtime
// dependency on it -- and the scanner that forbids even its NAME in atlas/ is why this sentence
// does not use it.
//
// THREE ARMS, and the first one exists to prove the fixture can actually fail:
//
//   1. THE ILLEGAL PATH. Publish the swap as two per-slot writes, the way a patch would have to.
//      Between them, one task sits in two robots' hands -- and the validator says so. This is not
//      a hypothetical: it is the exact reason S0e is a transaction and not two patches, and if this
//      arm does not record an error then the test proves nothing about the arm that follows.
//
//   2. THE TRANSACTION. The same swap, published as one validated whole-fleet vector. Zero errors.
//
//   3. THE OPENED RACE. The framework OPENS a task on its own thread while the scheduler is
//      thinking. The transaction refuses -- and what the framework then sees is the untouched
//      previous generation, which it also accepts without error. Fail-closed means the fallback is
//      legal too, not merely that we declined.
#include <cstdio>
#include <list>
#include <vector>

#include "TaskManager.h"  // PRISTINE (the pristine inc is first on the include path)

#include "core/task.h"
#include "schedule/reassignment_transaction.h"

// ---- no-op Logger sink (I/O double; the SUT is the validator, not the log) --------------------
Logger::Logger(std::string, int) {}
void Logger::log_info(std::string) {}
void Logger::log_info(std::string, int) {}
void Logger::log_fatal(std::string) {}
void Logger::log_fatal(std::string, int) {}
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}
void Logger::flush() {}

namespace {

int g_checks = 0;
int g_fail = 0;
void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "reassignment_validator: FAIL: %s\n", what);
    }
}

atlas::RobotSuffixIdentity suffix(int r, std::uint64_t d, long long g) {
    return atlas::RobotSuffixIdentity{r, d, g};
}

}  // namespace

int main() {
    // Three tasks, one errand each, so nothing opens unless a robot is put on its errand cell.
    std::vector<std::list<int>> templ = {{10}, {11}, {12}};

    // --- ARM 1: THE ILLEGAL PATH. Two per-slot writes, which is all a patch could ever do. ------
    {
        Logger lg("/dev/null");
        TaskManager tm(templ, /*num_of_agents=*/2);
        tm.set_logger(&lg);
        tm.set_num_tasks_reveal(1.0f);
        tm.reveal_tasks(0);

        std::vector<int> accepted = {0, 1};   // robot0 -> task0, robot1 -> task1 (both UNOPENED)
        tm.set_task_assignment(accepted, 0);
        check(tm.get_number_errors() == 0, "the initial assignment is clean");

        // Now SWAP them, one slot at a time. There is no order that avoids this: write robot 0's
        // slot first and task 1 is in two hands; write robot 1's first and task 0 is.
        std::vector<int> half = {1, 1};       // robot0 took task1; robot1 still holds task1
        tm.set_task_assignment(half, 1);
        check(tm.get_number_errors() > 0,
              "THE PER-SLOT PATH IS ILLEGAL, and the protected validator says so: one task in two "
              "agents' hands. This is the state a sequence of writes MUST pass through to swap, "
              "and the planner reads the vector between the writes");
    }

    // --- ARM 2: THE TRANSACTION. The same swap, one validated whole-fleet vector. --------------
    {
        Logger lg("/dev/null");
        TaskManager tm(templ, /*num_of_agents=*/2);
        tm.set_logger(&lg);
        tm.set_num_tasks_reveal(1.0f);
        tm.reveal_tasks(0);

        std::vector<int> accepted = {0, 1};
        tm.set_task_assignment(accepted, 0);
        check(tm.get_number_errors() == 0, "the initial assignment is clean");

        // Atlas's view of that same observation: both tasks assigned and UNOPENED.
        const std::vector<atlas::TaskSnapshot> tasks = {
            atlas::TaskSnapshot(0, 0, /*assigned=*/0, /*next=*/0, {10}),
            atlas::TaskSnapshot(1, 0, /*assigned=*/1, /*next=*/0, {11}),
            atlas::TaskSnapshot(2, 0, /*assigned=*/-1, /*next=*/0, {12})};

        const atlas::UnopenedReassignmentTransaction tx =
            atlas::UnopenedReassignmentTransaction::build(
                /*generation=*/0,
                {{0, 0, 0}, {1, 1, 1}},          // both release
                {{0, 1, 0}, {1, 0, 1}},          // and cross-claim
                {{0, 0, 0}, {1, 0, 1}},
                {suffix(0, 0xA, 1), suffix(1, 0xB, 1)});

        std::vector<int> live = accepted;
        const atlas::ReassignResult r =
            tx.apply(live, 0, tasks, accepted, {suffix(0, 0xA, 1), suffix(1, 0xB, 1)});
        check(r.applied && r.reject == atlas::ReassignReject::None, "the transaction validates");
        check(live == (std::vector<int>{1, 0}), "and the swap is expressed as ONE vector");

        // AND THE PROTECTED VALIDATOR ACCEPTS IT. This is the whole claim of S0e.
        tm.set_task_assignment(live, 1);
        check(tm.get_number_errors() == 0,
              "THE PROTECTED VALIDATOR ACCEPTS THE SWAP when it arrives as one whole-fleet vector. "
              "The same exchange, published as two slot writes, is a schedule error -- and a "
              "schedule error invalidates every number the run produces");
    }

    // --- ARM 3: THE OPENED RACE. Refuse -- and the fallback must be legal too. -----------------
    {
        Logger lg("/dev/null");
        TaskManager tm(templ, /*num_of_agents=*/2);
        tm.set_logger(&lg);
        tm.set_num_tasks_reveal(1.0f);
        tm.reveal_tasks(0);

        std::vector<int> accepted = {0, 1};
        tm.set_task_assignment(accepted, 0);

        // The framework's own thread now OPENS task 1: robot 1 reaches its errand cell (11). An
        // opened task belongs to its robot, and the validator will reject any attempt to move it.
        std::vector<State> states = {State(0), State(11)};
        std::vector<int> live = accepted;
        tm.update_tasks(states, live, 1);

        // Atlas's FRESH observation sees that: task 1 is open.
        const std::vector<atlas::TaskSnapshot> fresh = {
            atlas::TaskSnapshot(0, 0, 0, /*next=*/0, {10}),
            atlas::TaskSnapshot(1, 0, 1, /*next=*/1, {11})};   // OPENED

        // The transaction was built a moment earlier, when it was still unopened.
        const atlas::UnopenedReassignmentTransaction tx =
            atlas::UnopenedReassignmentTransaction::build(
                0, {{0, 0, 0}, {1, 1, 1}}, {{0, 1, 0}, {1, 0, 1}}, {{0, 0, 0}, {1, 0, 1}},
                {suffix(0, 0xA, 1), suffix(1, 0xB, 1)});

        std::vector<int> candidate = live;
        const atlas::ReassignResult r =
            tx.apply(candidate, 0, fresh, live, {suffix(0, 0xA, 1), suffix(1, 0xB, 1)});
        check(r.reject == atlas::ReassignReject::TaskOpened && !r.applied,
              "the opened race is refused");
        check(candidate == live, "and the accepted vector survives byte for byte");

        // FAIL-CLOSED MEANS THE FALLBACK IS LEGAL TOO. Declining is not enough: what the framework
        // actually receives is the untouched previous generation, and IT must also validate clean.
        const int before = tm.get_number_errors();
        tm.set_task_assignment(candidate, 2);
        check(tm.get_number_errors() == before,
              "AND THE UNTOUCHED GENERATION IS STILL ACCEPTED. A mechanism that refuses correctly "
              "but leaves an illegal vector behind has not failed closed -- it has just failed");
    }

    if (g_fail != 0) {
        std::fprintf(stderr, "reassignment_validator: %d/%d FAILURE(S)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("reassignment_validator: %d checks, 0 failures\n", g_checks);
    return 0;
}

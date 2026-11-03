#include "../src/dp_fork/guide_astar_quantum.h"

#include <cassert>
#include <cstdlib>
#include <iostream>
#include <string>

using guide_astar_quantum::AbortReason;
using guide_astar_quantum::AttemptReceipt;
using guide_astar_quantum::Control;
using guide_astar_quantum::Totals;

namespace {

void test_parse_quantum() {
    assert(guide_astar_quantum::parse_quantum(nullptr) == 0);
    assert(guide_astar_quantum::parse_quantum("") == 0);
    assert(guide_astar_quantum::parse_quantum("off") == 0);
    assert(guide_astar_quantum::parse_quantum("0") == 0);
    assert(guide_astar_quantum::parse_quantum("-1") == 0);
    assert(guide_astar_quantum::parse_quantum("invalid") == 0);
    assert(guide_astar_quantum::parse_quantum("17") == 17);
    assert(guide_astar_quantum::parse_quantum("999999999") ==
           guide_astar_quantum::kMaxExpansionQuantum);
}

void test_disabled_control_never_stops() {
    const Control control(0);
    assert(!control.enabled());
    assert(!control.reached(0));
    assert(!control.reached(1000000));
}

void test_enabled_control_stops_at_exact_quantum() {
    const Control control(3);
    assert(control.enabled());
    assert(!control.reached(0));
    assert(!control.reached(2));
    assert(control.reached(3));
    assert(control.reached(4));
}

void test_global_deadline_has_precedence() {
    const Control control(3);
    assert(control.abort_reason(true, 3) == AbortReason::global_deadline);
    assert(control.abort_reason(false, 3) == AbortReason::expansion_quantum);
    assert(control.abort_reason(false, 2) == AbortReason::none);
}

void test_receipt_aggregation_preserves_invariant() {
    Totals totals;
    totals = guide_astar_quantum::add_receipt(
        totals, AttemptReceipt::completed(5, 8));
    totals = guide_astar_quantum::add_receipt(
        totals, AttemptReceipt::aborted(AbortReason::expansion_quantum, 3, 6));
    totals = guide_astar_quantum::add_receipt(
        totals, AttemptReceipt::aborted(AbortReason::global_deadline, 2, 4));
    totals = guide_astar_quantum::add_receipt(
        totals, AttemptReceipt::no_path(7, 9));

    assert(totals.started == 4);
    assert(totals.completed == 1);
    assert(totals.quantum_aborted == 1);
    assert(totals.deadline_aborted == 1);
    assert(totals.no_path == 1);
    assert(totals.expanded == 17);
    assert(totals.generated == 27);
    assert(totals.has_valid_outcome_partition());
}

void test_environment_gate(const std::string& mode) {
    if (mode == "unset") {
        unsetenv("LORR_GUIDE_ASTAR_QUANTUM");
        assert(guide_astar_quantum::read_quantum_from_environment() == 0);
        return;
    }
    if (mode == "on") {
        setenv("LORR_GUIDE_ASTAR_QUANTUM", "64", 1);
        assert(guide_astar_quantum::read_quantum_from_environment() == 64);
        return;
    }
    if (mode == "off") {
        setenv("LORR_GUIDE_ASTAR_QUANTUM", "off", 1);
        assert(guide_astar_quantum::read_quantum_from_environment() == 0);
        return;
    }
    assert(false && "unknown environment test mode");
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc == 2) {
        test_environment_gate(argv[1]);
        std::cout << "guide_astar_quantum_test: " << argv[1] << " passed\n";
        return 0;
    }

    test_parse_quantum();
    test_disabled_control_never_stops();
    test_enabled_control_stops_at_exact_quantum();
    test_global_deadline_has_precedence();
    test_receipt_aggregation_preserves_invariant();
    std::cout << "guide_astar_quantum_test: passed\n";
    return 0;
}

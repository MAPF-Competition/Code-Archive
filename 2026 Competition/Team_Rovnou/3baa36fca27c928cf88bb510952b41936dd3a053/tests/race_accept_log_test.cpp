// RF0 acceptance ledger tests for src/dp_fork/race_accept_log.h.
// Framework-light: pure action-block summaries and deterministic log format.
#include <cassert>
#include <iostream>
#include <sstream>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/race_accept_log.h"

namespace Accept = DPFork::RaceAcceptLog;

namespace {

void test_hash_is_deterministic_and_sensitive() {
    const std::vector<std::vector<Action>> a = {
        {Action::FW, Action::W},
        {Action::CR, Action::FW},
    };
    const std::vector<std::vector<Action>> b = {
        {Action::FW, Action::W},
        {Action::CCR, Action::FW},
    };
    assert(Accept::prefix_hash(a) == Accept::prefix_hash(a));
    assert(Accept::prefix_hash(a) != Accept::prefix_hash(b));
}

void test_summary_counts_changed_and_improved_agents() {
    const std::vector<std::vector<Action>> before = {
        {Action::W, Action::W},
        {Action::FW, Action::W},
        {Action::CR, Action::W},
    };
    const std::vector<std::vector<Action>> after = {
        {Action::FW, Action::W},
        {Action::FW, Action::W},
        {Action::CCR, Action::W},
    };
    const std::vector<int> old_h = {5, 4, 2};
    const std::vector<int> new_h = {3, 4, 3};
    const Accept::Summary s =
        Accept::summarize(before, after, old_h, new_h, 10, 17);
    assert(s.accepted);
    assert(s.score_delta == 7);
    assert(s.changed_agents == 2);
    assert(s.improved_agents == 1);
    assert(s.h_delta_sum == 1);
    assert(s.prefix_hash == Accept::prefix_hash(after));
}

void test_emit_format() {
    Accept::Summary s;
    s.accepted = true;
    s.episode = 12;
    s.score_delta = 5;
    s.changed_agents = 3;
    s.improved_agents = 2;
    s.h_delta_sum = 9;
    s.prefix_hash = 0xabcdu;
    std::ostringstream os;
    Accept::emit(os, s);
    const std::string row = os.str();
    assert(row.find("[ACCEPT] ") == 0);
    assert(row.find("ep=12") != std::string::npos);
    assert(row.find("followup_n=0") != std::string::npos);
    assert(row.find("divergence=0") != std::string::npos);
    assert(row.find("divergence_slots=0") != std::string::npos);
    assert(row.find("score_delta=5") != std::string::npos);
    assert(row.find("changed=3") != std::string::npos);
    assert(row.find("improved=2") != std::string::npos);
    assert(row.find("h_delta=9") != std::string::npos);
    assert(row.find("prefix_hash=0xabcd") != std::string::npos);
    assert(row.find("current_hash=0x0") != std::string::npos);
}

void test_divergence_counts_action_slots() {
    const std::vector<std::vector<Action>> accepted = {
        {Action::FW, Action::W},
        {Action::CR},
    };
    const std::vector<std::vector<Action>> current = {
        {Action::FW, Action::CR},
        {},
        {Action::W},
    };
    const Accept::Divergence d = Accept::divergence_from(accepted, current);
    assert(d.slots == 4);
    assert(d.changed == 3);
    assert(d.current_hash == Accept::prefix_hash(current));
}

void test_ledger_emits_followup_divergence() {
    const std::vector<std::vector<Action>> accepted = {
        {Action::FW, Action::W},
        {Action::CR, Action::W},
    };
    const std::vector<std::vector<Action>> current = {
        {Action::FW, Action::W},
        {Action::CCR, Action::W},
    };
    Accept::Summary s;
    s.accepted = true;
    s.episode = 20;
    s.prefix_hash = Accept::prefix_hash(accepted);

    Accept::Ledger ledger;
    ledger.record(s, accepted);
    std::ostringstream none;
    ledger.emit_due(none, 20, current);
    assert(none.str().empty());

    std::ostringstream one;
    ledger.emit_due(one, 21, current);
    const std::string row = one.str();
    assert(row.find("[ACCEPT] ") == 0);
    assert(row.find("ep=20") != std::string::npos);
    assert(row.find("followup_n=1") != std::string::npos);
    assert(row.find("divergence=1") != std::string::npos);
    assert(row.find("divergence_slots=4") != std::string::npos);
    assert(row.find("current_hash=0x") != std::string::npos);
}

}  // namespace

int main() {
    test_hash_is_deterministic_and_sensitive();
    test_summary_counts_changed_and_improved_agents();
    test_emit_format();
    test_divergence_counts_action_slots();
    test_ledger_emits_followup_divergence();
    std::cout << "race_accept_log_test: all checks passed\n";
    return 0;
}

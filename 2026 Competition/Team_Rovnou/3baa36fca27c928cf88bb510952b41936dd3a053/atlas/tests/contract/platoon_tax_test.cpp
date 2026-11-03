// P0.5 — the platoon-tax counterfactual, measured as a FLEET VECTOR.
//
// The question this instrument answers: on a real tick, how many forwards does
// the incumbent executor refuse that the official resolver would have accepted?
// The whole architecture of the executor branch rests on that number, and there
// are two ways to inflate it:
//
//   * flip robots to GO ONE AT A TIME. Two newly admitted movers can contest the
//     same cell, and each is counted a win in isolation.
//   * report `certified_new_fw` and quietly drop `displaced_incumbent`. Admitting
//     a new mover can knock out a mover the incumbent already had going: the
//     resolver runs in agent-ID order, and a lower id that was previously
//     stopped now wins a cell a higher id was taking.
//
// So the counterfactual is a single vector, and the headline is the NET.
//
// Every expectation here is cross-checked against the real `ActionModel::step`
// (see oracle.h) -- these fixtures are not a description of atlas, they are a
// description of the simulator.
#include <cassert>
#include <vector>

#include "../../exec/platoon_tax.h"
#include "oracle.h"

using namespace atlas_test;

namespace {

constexpr int kCols = 6;
constexpr int kRows = 3;
constexpr int kFree = 0;   // Grid::map: 1 == wall

// 3x6 open grid.
std::vector<int> open_map() { return std::vector<int>(kRows * kCols, kFree); }

atlas::GridView view(const std::vector<int>& map) {
    return atlas::GridView{kRows, kCols, &map};
}

atlas::AgentState agent(int loc, int ori, int cmax, atlas::Act cur = atlas::Act::NA,
                        int ccount = 0) {
    atlas::AgentState a;
    a.location = loc;
    a.orientation = ori;
    a.counter_count = ccount;
    a.counter_max = cmax;
    a.current_action = cur;
    return a;
}

// `B` in the handoff: what the incumbent commanded. GO(FW) or STOP(->W).
std::vector<atlas::Act> incumbent(std::initializer_list<int> go_fw) {
    std::vector<atlas::Act> b;
    for (int g : go_fw) b.push_back(g ? atlas::Act::FW : atlas::Act::W);
    return b;
}

// --- the headline fixture -------------------------------------------------- #

// A three-robot column: the incumbent's head-only rule moves the head alone.
// The resolver accepts all three. new = 2, displaced = 0.
void a_train_of_three_yields_two_new_forwards_and_no_displacement() {
    const std::vector<int> map = open_map();
    const std::vector<atlas::AgentState> prev = {
        agent(0, 0, 1), agent(1, 0, 1), agent(2, 0, 1)};
    // Agents 0 and 1 are stopped behind the head; agent 2 (the head) goes.
    const std::vector<atlas::Act> b = incumbent({0, 0, 1});
    const std::vector<atlas::Act> staged(3, atlas::Act::FW);
    const std::vector<char> in_delay(3, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    assert(t.eligible_stopped_fw == 2);
    assert(t.certified_new_fw == 2);
    assert(t.displaced_incumbent == 0);
    assert(t.net_extra_fw == 2);
    assert(t.incumbent_accepted_fw == 1);
    assert(t.baseline_resolver_mismatch == 0);
    // 2 / (1 + 2)
    assert(t.certified_new_fw_boundary_start == 2);
    assert(t.certified_new_fw_mid_fw == 0);
}

// --- the traps ------------------------------------------------------------- #

// Two stopped robots enter the same free cell from different directions. Flipped
// ONE AT A TIME each looks like a win; as a vector the resolver admits exactly
// one (lower agent id). The counterfactual must be the vector.
void a_contested_wedge_admits_one_not_two() {
    const std::vector<int> map = open_map();
    // agent 0 at (0,0) facing east -> cell 1; agent 1 at (1,1) facing north -> cell 1.
    const std::vector<atlas::AgentState> prev = {agent(0, 0, 1), agent(7, 3, 1)};
    const std::vector<atlas::Act> b = incumbent({0, 0});
    const std::vector<atlas::Act> staged(2, atlas::Act::FW);
    const std::vector<char> in_delay(2, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    assert(t.eligible_stopped_fw == 2);
    assert(t.certified_new_fw == 1);      // NOT 2
    assert(t.displaced_incumbent == 0);
    assert(t.net_extra_fw == 1);
}

// Admitting a stopped robot can knock out one the incumbent already had moving:
// the resolver runs in agent-ID order, so a lower id that the incumbent had
// stopped takes the cell a higher id was about to enter. The net is what counts.
void a_new_mover_can_displace_an_incumbent_mover() {
    const std::vector<int> map = open_map();
    // agent 0 at (0,0) facing east -> cell 1.  agent 1 at (1,1) facing north -> cell 1.
    // The incumbent (for whatever plan reason) had 1 going and 0 stopped.
    const std::vector<atlas::AgentState> prev = {agent(0, 0, 1), agent(7, 3, 1)};
    const std::vector<atlas::Act> b = incumbent({0, 1});
    const std::vector<atlas::Act> staged(2, atlas::Act::FW);
    const std::vector<char> in_delay(2, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    assert(t.incumbent_accepted_fw == 1);
    assert(t.certified_new_fw == 1);        // agent 0 admitted
    assert(t.displaced_incumbent == 1);     // agent 1 knocked out
    assert(t.net_extra_fw == 0);            // the honest headline
}

// A frozen leader really does block: nothing to recover.
void a_frozen_leader_offers_no_tax() {
    const std::vector<int> map = open_map();
    const std::vector<atlas::AgentState> prev = {agent(0, 0, 1), agent(1, 0, 1)};
    // agent 1 is parked (staged W); agent 0 is stopped behind it.
    const std::vector<atlas::Act> b = incumbent({0, 0});
    const std::vector<atlas::Act> staged = {atlas::Act::FW, atlas::Act::W};
    const std::vector<char> in_delay(2, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    assert(t.eligible_stopped_fw == 1);
    assert(t.certified_new_fw == 0);
    assert(t.net_extra_fw == 0);
}

// A four-robot rotation is vetoed by the simulator. Zero tax, and the
// certificate must converge rather than churn.
void a_four_cycle_offers_no_tax() {
    const std::vector<int> map = open_map();
    const std::vector<atlas::AgentState> prev = {
        agent(0, 0, 1), agent(1, 1, 1), agent(7, 2, 1), agent(6, 3, 1)};
    const std::vector<atlas::Act> b = incumbent({0, 0, 0, 0});
    const std::vector<atlas::Act> staged(4, atlas::Act::FW);
    const std::vector<char> in_delay(4, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    assert(t.certified_new_fw == 0);
    assert(t.displaced_incumbent == 0);
    assert(t.certificate_rounds >= 1);
}

// A perpendicular cross clips corners: one goes, one does not.
void a_perpendicular_cross_admits_one() {
    const std::vector<int> map = open_map();
    const std::vector<atlas::AgentState> prev = {agent(0, 0, 1), agent(6, 3, 1)};
    const std::vector<atlas::Act> b = incumbent({0, 0});
    const std::vector<atlas::Act> staged(2, atlas::Act::FW);
    const std::vector<char> in_delay(2, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});
    assert(t.certified_new_fw == 1);
}

// --- eligibility and accounting -------------------------------------------- #

// A delayed robot is not eligible: the simulator forces its STOP regardless.
void a_delayed_robot_is_not_eligible() {
    const std::vector<int> map = open_map();
    const std::vector<atlas::AgentState> prev = {agent(0, 0, 1), agent(1, 0, 1)};
    const std::vector<atlas::Act> b = incumbent({0, 1});
    const std::vector<atlas::Act> staged(2, atlas::Act::FW);
    std::vector<char> in_delay = {1, 0};

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    assert(t.eligible_stopped_fw == 0);
    assert(t.certified_new_fw == 0);
    assert(t.non_delay_agent_ticks == 1);
}

// A robot mid-forward is a FOLLOWER recovery, not a boundary start. The split
// matters: entering a paused leader's cell is a different mechanism from
// starting behind a moving one, and only one of them needs the leader to move.
void the_new_forwards_split_by_counter_phase() {
    const std::vector<int> map = open_map();
    // agent 0 is mid-FW (counter 1 of 3) and stopped; agent 1 is at a boundary.
    const std::vector<atlas::AgentState> prev = {
        agent(0, 0, 3, atlas::Act::FW, 1), agent(2, 0, 3)};
    const std::vector<atlas::Act> b = incumbent({0, 0});
    const std::vector<atlas::Act> staged(2, atlas::Act::FW);
    const std::vector<char> in_delay(2, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    assert(t.certified_new_fw == 2);
    assert(t.certified_new_fw_mid_fw == 1);
    assert(t.certified_new_fw_boundary_start == 1);
}

// If the incumbent's OWN vector is not accepted verbatim by the resolver, the
// adapter is wrong (or the executor is unsafe) -- either way the tax number is
// meaningless. This counter must be zero on every real tick.
void the_baseline_mismatch_guard_fires_when_the_incumbent_is_unsafe() {
    const std::vector<int> map = open_map();
    // A head-on swap: no safe executor would command this, so the guard fires.
    const std::vector<atlas::AgentState> prev = {agent(0, 0, 1), agent(1, 2, 1)};
    const std::vector<atlas::Act> b = incumbent({1, 1});
    const std::vector<atlas::Act> staged(2, atlas::Act::FW);
    const std::vector<char> in_delay(2, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});
    assert(t.baseline_resolver_mismatch == 2);
    assert(t.incumbent_accepted_fw == 0);
}

// --- the aggregate share --------------------------------------------------- #

void the_share_divides_by_the_incumbent_plus_the_net() {
    atlas::TaxTotals totals;
    totals.incumbent_accepted_fw = 100;
    totals.certified_new_fw = 30;
    totals.displaced_incumbent = 10;
    totals.non_delay_agent_ticks = 1000;
    // net 20; share = 20 / (100 + 20)
    assert(totals.net_extra_fw() == 20);
    const double share = totals.platoon_tax_share();
    assert(share > 0.1666 && share < 0.1667);
    assert(totals.net_extra_fw_per_agent_tick() == 0.02);
}

// A net-negative tick must not be laundered into a positive share by the
// max(0, ...) in the denominator.
void a_negative_net_reports_a_negative_share() {
    atlas::TaxTotals totals;
    totals.incumbent_accepted_fw = 100;
    totals.certified_new_fw = 5;
    totals.displaced_incumbent = 15;
    totals.non_delay_agent_ticks = 1000;
    assert(totals.net_extra_fw() == -10);
    assert(totals.platoon_tax_share() < 0.0);
}

// The CEILING is what actually closed the P0.5 gate: `eligible_stopped_fw` is
// the entire population any executor could ever release, so certifying 100% of
// it bounds the tax from above. On orz that bound is 2.87% share -- below the 5%
// bar -- so no subset selection, no smarter certificate, and no executor
// rewrite could have passed. Measured tax 0.88%.
void the_ceiling_bounds_any_possible_executor() {
    atlas::TaxTotals totals;
    totals.incumbent_accepted_fw = 4805443;   // orz, 3-seed mean
    totals.eligible_stopped_fw = 141846;
    totals.non_delay_agent_ticks = 8889713;
    totals.certified_new_fw = 43470;
    totals.displaced_incumbent = 622;

    const double ceiling = totals.ceiling_share();
    const double measured = totals.platoon_tax_share();
    assert(measured < ceiling);              // the tax can never exceed its ceiling
    assert(ceiling > 0.028 && ceiling < 0.029);   // 2.87%
    assert(ceiling < 0.05);                  // ...and the ceiling is below the bar
    assert(totals.ceiling_per_agent_tick() > 0.015);
}

void an_empty_run_does_not_divide_by_zero() {
    atlas::TaxTotals totals;
    assert(totals.platoon_tax_share() == 0.0);
    assert(totals.net_extra_fw_per_agent_tick() == 0.0);
    assert(totals.ceiling_share() == 0.0);
    assert(totals.ceiling_per_agent_tick() == 0.0);
}

// --- scratch reuse --------------------------------------------------------- #

// Ten thousand robots per tick, sixty thousand ticks: a per-call allocation is
// how a diagnostic destroys the run it is measuring. The scratch must survive
// the call, and reusing it must not change a single counter.
void the_scratch_is_reused_and_changes_nothing() {
    const std::vector<int> map = open_map();
    const std::vector<atlas::AgentState> prev = {
        agent(0, 0, 1), agent(1, 0, 1), agent(2, 0, 1)};
    const std::vector<atlas::Act> b = incumbent({0, 0, 1});
    const std::vector<atlas::Act> staged(3, atlas::Act::FW);
    const std::vector<char> in_delay(3, 0);

    atlas::TaxScratch shared;
    const atlas::TaxTick first =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, shared, atlas::AgentSize{1.0f});
    for (int i = 0; i < 50; ++i) {
        const atlas::TaxTick again =
            atlas::measure_tick(view(map), prev, b, staged, in_delay, shared, atlas::AgentSize{1.0f});
        assert(again.certified_new_fw == first.certified_new_fw);
        assert(again.displaced_incumbent == first.displaced_incumbent);
        assert(again.net_extra_fw == first.net_extra_fw);
        assert(again.incumbent_accepted_fw == first.incumbent_accepted_fw);
    }
    atlas::TaxScratch fresh;
    const atlas::TaxTick cold =
        atlas::measure_tick(view(map), prev, b, staged, in_delay, fresh, atlas::AgentSize{1.0f});
    assert(cold.certified_new_fw == first.certified_new_fw);
}

// --- the simulator has the last word --------------------------------------- #

// Whatever the tax says the resolver would accept, the REAL simulator must
// accept verbatim. Otherwise the number is a fiction about a machine that does
// not exist.
void the_certified_vector_is_accepted_by_the_real_simulator() {
    Grid g = make_grid("......\n......\n......\n", kRows, kCols,
                       "/tmp/atlas_platoon_tax.map");
    ActionModelWithRotate m(g, 1.0f);

    const std::vector<State> prev = {state_at(0, 0, 1), state_at(1, 0, 1),
                                     state_at(2, 0, 1)};
    const std::vector<int> map = open_map();
    const std::vector<atlas::AgentState> aprev = {
        agent(0, 0, 1), agent(1, 0, 1), agent(2, 0, 1)};
    const std::vector<atlas::Act> b = incumbent({0, 0, 1});
    const std::vector<atlas::Act> staged(3, atlas::Act::FW);
    const std::vector<char> in_delay(3, 0);

    atlas::TaxScratch scratch;
    const atlas::TaxTick t =
        atlas::measure_tick(view(map), aprev, b, staged, in_delay, scratch, atlas::AgentSize{1.0f});

    std::vector<Action> requested;
    for (atlas::Act a : t.certified) {
        requested.push_back(static_cast<Action>(static_cast<int>(a)));
    }
    const Decision d = official_step(m, prev, requested);
    for (std::size_t i = 0; i < requested.size(); ++i) {
        assert(d.decided[i] == requested[i]);   // zero forced waits
    }
    int forwards = 0;
    for (Action a : d.decided) forwards += (a == Action::FW);
    assert(forwards == 3);
}

}  // namespace

int main() {
    a_train_of_three_yields_two_new_forwards_and_no_displacement();
    a_contested_wedge_admits_one_not_two();
    a_new_mover_can_displace_an_incumbent_mover();
    a_frozen_leader_offers_no_tax();
    a_four_cycle_offers_no_tax();
    a_perpendicular_cross_admits_one();
    a_delayed_robot_is_not_eligible();
    the_new_forwards_split_by_counter_phase();
    the_baseline_mismatch_guard_fires_when_the_incumbent_is_unsafe();
    the_share_divides_by_the_incumbent_plus_the_net();
    the_ceiling_bounds_any_possible_executor();
    a_negative_net_reports_a_negative_share();
    an_empty_run_does_not_divide_by_zero();
    the_scratch_is_reused_and_changes_nothing();
    the_certified_vector_is_accepted_by_the_real_simulator();
    return 0;
}

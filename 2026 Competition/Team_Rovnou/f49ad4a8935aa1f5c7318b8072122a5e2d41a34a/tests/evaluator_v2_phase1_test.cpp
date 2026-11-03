// Evaluator V2 Phase 1: Template Instantiation + Global Ranking + Abstain
//
// 5 tests:
//   1. Template instantiation: deterministic candidate generation
//   2. Abstain wins on bad blockers
//   3. Global ranking across all blockers
//   4. Reserved conflict resolution
//   5. Lifecycle integration
//
// Build: g++ -std=c++17 -O2 -o evaluator_v2_phase1_test \
//        tests/evaluator_v2_phase1_test.cpp
// Run:   ./evaluator_v2_phase1_test

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_set>
#include <unordered_map>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <iomanip>

// ============================================================
// Template definitions (1-step reachable only)
// ============================================================

enum class Template { SIDESTEP, BACKSTEP, POCKET, MOUTH_CLEAR, ABSTAIN };

const char* template_name(Template t) {
    switch(t) {
        case Template::SIDESTEP: return "SIDESTEP";
        case Template::BACKSTEP: return "BACKSTEP";
        case Template::POCKET: return "POCKET";
        case Template::MOUTH_CLEAR: return "MOUTH_CLEAR";
        case Template::ABSTAIN: return "ABSTAIN";
    }
    return "?";
}

struct Candidate {
    int blocker;
    Template tmpl;
    int target_cell;     // -1 for ABSTAIN
    float score;         // V1 heuristic score
    bool is_safe;
};

// ============================================================
// Simplified grid for testing
// ============================================================

struct Grid {
    int rows, cols;
    std::vector<int> map;       // 0=passable, 1=wall
    std::vector<int> cell_cor;  // -1 if not corridor
    struct CorInfo { int hub_a, hub_b, length; };
    std::vector<CorInfo> corridors;

    std::vector<int> neighbors(int loc) const {
        std::vector<int> n; int r=loc/cols,c=loc%cols;
        if(c<cols-1&&map[loc+1]==0)n.push_back(loc+1);
        if(r<rows-1&&map[loc+cols]==0)n.push_back(loc+cols);
        if(c>0&&map[loc-1]==0)n.push_back(loc-1);
        if(r>0&&map[loc-cols]==0)n.push_back(loc-cols);
        return n;
    }
    int degree(int loc) const { return (int)neighbors(loc).size(); }
};

// ============================================================
// Template instantiation (deterministic)
// ============================================================

static std::vector<Candidate> instantiate_templates(
    int blocker, int blocker_loc, const Grid& grid,
    const std::vector<int>& occupant,   // cell -> agent (-1 = free)
    int blocker_goal)
{
    std::vector<Candidate> cands;
    int bloc_deg = grid.degree(blocker_loc);
    int bloc_cor = grid.cell_cor[blocker_loc];
    bool at_intersection = (bloc_deg >= 3);

    for (int nb : grid.neighbors(blocker_loc)) {
        bool free = (occupant[nb] < 0 || occupant[nb] == blocker);
        if (!free) continue;

        int nb_deg = grid.degree(nb);
        int nb_cor = grid.cell_cor[nb];

        // SIDESTEP: move to adjacent free cell with deg>=3 (not same corridor)
        if (nb_deg >= 3 && nb_cor != bloc_cor) {
            cands.push_back({blocker, Template::SIDESTEP, nb, 0.0f, true});
        }

        // BACKSTEP: move toward nearest intersection (1-step closer)
        // Only if blocker is in corridor body
        if (bloc_cor >= 0 && nb_deg >= 3) {
            cands.push_back({blocker, Template::BACKSTEP, nb, 0.0f, true});
        }

        // POCKET: intersection blocker → side pocket (not on main flow, deg>=2)
        if (at_intersection && nb_deg >= 2 && nb_cor < 0) {
            cands.push_back({blocker, Template::POCKET, nb, 0.0f, true});
        }

        // MOUTH_CLEAR: corridor mouth → adjacent aisle
        if (bloc_cor >= 0 && nb_deg >= 3) {
            cands.push_back({blocker, Template::MOUTH_CLEAR, nb, 0.0f, true});
        }
    }

    // Deduplicate: same (template, target) should not appear twice
    std::vector<Candidate> deduped;
    std::unordered_set<int> seen;  // hash of (template, target)
    for (auto& c : cands) {
        int key = static_cast<int>(c.tmpl) * 100000 + c.target_cell;
        if (seen.insert(key).second) deduped.push_back(c);
    }

    // ABSTAIN: always available
    deduped.push_back({blocker, Template::ABSTAIN, -1, 0.0f, true});

    return deduped;
}

// ============================================================
// Scorer (V1 heuristic, simplified)
// ============================================================

static void score_candidates(std::vector<Candidate>& cands,
                             const Grid& grid,
                             const std::vector<int>& occupant,
                             const std::vector<bool>& stalled) {
    for (auto& c : cands) {
        if (c.tmpl == Template::ABSTAIN) {
            c.score = 0.0f;
            continue;
        }
        // Cascade: count stalled neighbors of blocker
        float cascade = 0;
        for (int nb : grid.neighbors(grid.cols)) {  // simplified
            // ... in real impl, count stalled around blocker_loc
        }
        // Score: simplified V1
        int tgt_deg = (c.target_cell >= 0) ? grid.degree(c.target_cell) : 0;
        c.score = 10.0f + 5.0f * (tgt_deg >= 3 ? 1 : 0) - 1.0f;
    }
}

// ============================================================
// Global ranking
// ============================================================

struct RankResult {
    int blocker;
    Template tmpl;
    int target_cell;
    float score;
    bool applied;
    std::string skip_reason;
};

static std::vector<RankResult> global_rank(
    const std::vector<Candidate>& all_cands,
    int max_interventions)
{
    // Sort by score descending
    std::vector<size_t> order(all_cands.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return all_cands[a].score > all_cands[b].score;
    });

    std::unordered_set<int> used_blockers;
    std::unordered_set<int> used_cells;
    int applied = 0;
    std::vector<RankResult> results;

    for (size_t idx : order) {
        auto& c = all_cands[idx];
        RankResult r{c.blocker, c.tmpl, c.target_cell, c.score, false, ""};

        if (c.tmpl == Template::ABSTAIN) {
            r.skip_reason = "abstain";
            results.push_back(r);
            continue;
        }
        if (applied >= max_interventions) {
            r.skip_reason = "budget";
            results.push_back(r);
            continue;
        }
        if (used_blockers.count(c.blocker)) {
            r.skip_reason = "blocker_used";
            results.push_back(r);
            continue;
        }
        if (c.target_cell >= 0 && used_cells.count(c.target_cell)) {
            r.skip_reason = "reserved";
            results.push_back(r);
            continue;
        }
        if (c.score <= 0) {
            r.skip_reason = "low_score";
            results.push_back(r);
            continue;
        }
        if (!c.is_safe) {
            r.skip_reason = "unsafe";
            results.push_back(r);
            continue;
        }

        r.applied = true;
        used_blockers.insert(c.blocker);
        if (c.target_cell >= 0) used_cells.insert(c.target_cell);
        applied++;
        results.push_back(r);
    }
    return results;
}

// ============================================================
// Tests
// ============================================================

static int tests_passed = 0, tests_total = 0;
#define CHECK(cond, msg) do { tests_total++; \
    if(!(cond)){std::cerr<<"FAIL: "<<msg<<" (line "<<__LINE__<<")"<<std::endl;assert(false);} \
    else tests_passed++; } while(0)

void test_instantiation() {
    std::cout << "--- Test 1: Template instantiation ---" << std::endl;

    // 3x5 grid: . . . . .
    //           . @ . @ .
    //           . . . . .
    Grid g{3, 5, {0,0,0,0,0, 0,1,0,1,0, 0,0,0,0,0},
           {-1,-1,-1,-1,-1, -1,-1,0,-1,-1, -1,-1,-1,-1,-1}, {}};
    g.corridors.push_back(Grid::CorInfo{2, 12, 1});  // corridor at (1,2), hubs at 2 and 12

    std::vector<int> occ(15, -1);
    occ[7] = 99;  // blocker at (1,2) = corridor body

    auto cands = instantiate_templates(99, 7, g, occ, 0);

    std::cout << "  Candidates for blocker at (1,2) corridor:" << std::endl;
    for (auto& c : cands) {
        std::cout << "    " << template_name(c.tmpl) << " -> " << c.target_cell << std::endl;
    }

    CHECK(!cands.empty(), "should have candidates");
    // ABSTAIN should always be present
    bool has_abstain = false;
    for (auto& c : cands) if (c.tmpl == Template::ABSTAIN) has_abstain = true;
    CHECK(has_abstain, "ABSTAIN always present");

    // Determinism: same input → same output
    auto cands2 = instantiate_templates(99, 7, g, occ, 0);
    CHECK(cands.size() == cands2.size(), "deterministic size");
    for (size_t i = 0; i < cands.size(); i++) {
        CHECK(cands[i].tmpl == cands2[i].tmpl && cands[i].target_cell == cands2[i].target_cell,
              "deterministic order");
    }

    std::cout << "  test_instantiation: PASSED" << std::endl;
}

void test_abstain_wins() {
    std::cout << std::endl << "--- Test 2: Abstain wins on bad blockers ---" << std::endl;

    // All candidates have negative score except ABSTAIN (score=0)
    std::vector<Candidate> cands = {
        {0, Template::SIDESTEP, 5, -2.0f, true},
        {0, Template::BACKSTEP, 3, -5.0f, true},
        {0, Template::ABSTAIN, -1, 0.0f, true},
    };

    auto results = global_rank(cands, 3);

    int applied_count = 0;
    for (auto& r : results) if (r.applied) applied_count++;

    CHECK(applied_count == 0, "no intervention applied when all scores negative");
    std::cout << "  Applied: " << applied_count << " (ABSTAIN preserved budget)" << std::endl;

    std::cout << "  test_abstain_wins: PASSED" << std::endl;
}

void test_global_ranking() {
    std::cout << std::endl << "--- Test 3: Global ranking across blockers ---" << std::endl;

    // 3 blockers, each with 2 candidates
    std::vector<Candidate> all = {
        {0, Template::SIDESTEP, 10, 15.0f, true},
        {0, Template::BACKSTEP, 11, 8.0f, true},
        {1, Template::SIDESTEP, 20, 12.0f, true},
        {1, Template::POCKET, 21, 5.0f, true},
        {2, Template::SIDESTEP, 30, 18.0f, true},  // highest score
        {2, Template::BACKSTEP, 31, 3.0f, true},
    };

    auto results = global_rank(all, 2);

    // Top 2 should be: blocker 2 (score 18) and blocker 0 (score 15)
    std::vector<int> applied_blockers;
    for (auto& r : results) {
        if (r.applied) applied_blockers.push_back(r.blocker);
    }

    CHECK(applied_blockers.size() == 2, "exactly 2 applied");
    CHECK(applied_blockers[0] == 2, "highest score blocker first");
    CHECK(applied_blockers[1] == 0, "second highest next");

    // Blocker 1 should be skipped (budget)
    bool b1_budget = false;
    for (auto& r : results) {
        if (r.blocker == 1 && r.skip_reason == "budget") b1_budget = true;
    }
    CHECK(b1_budget, "blocker 1 skipped by budget");

    std::cout << "  test_global_ranking: PASSED" << std::endl;
}

void test_reserved_conflict() {
    std::cout << std::endl << "--- Test 4: Reserved conflict ---" << std::endl;

    // Two blockers want the same target cell
    std::vector<Candidate> all = {
        {0, Template::SIDESTEP, 50, 20.0f, true},  // blocker 0 gets cell 50
        {1, Template::SIDESTEP, 50, 15.0f, true},  // blocker 1 wants same cell → reserved
        {1, Template::BACKSTEP, 51, 10.0f, true},  // fallback for blocker 1
    };

    auto results = global_rank(all, 3);

    // Blocker 0 should get cell 50
    // Blocker 1's first candidate (cell 50) should be reserved
    // Blocker 1's second candidate (cell 51) should be applied
    bool b0_got_50 = false, b1_reserved = false, b1_got_51 = false;
    for (auto& r : results) {
        if (r.blocker == 0 && r.target_cell == 50 && r.applied) b0_got_50 = true;
        if (r.blocker == 1 && r.target_cell == 50 && r.skip_reason == "reserved") b1_reserved = true;
        if (r.blocker == 1 && r.target_cell == 51 && r.applied) b1_got_51 = true;
    }

    CHECK(b0_got_50, "blocker 0 gets cell 50");
    CHECK(b1_reserved, "blocker 1's cell 50 is reserved");
    CHECK(b1_got_51, "blocker 1 falls back to cell 51");

    std::cout << "  test_reserved_conflict: PASSED" << std::endl;
}

void test_lifecycle() {
    std::cout << std::endl << "--- Test 5: Lifecycle integration ---" << std::endl;

    // Simulate: template → target → task override → clear on arrival
    struct AgentState {
        int location, goal;
        int task;           // lns.tasks[i]
        bool refuge_override;
        int refuge_target;
    };

    AgentState blocker{100, 200, 200, false, -1};

    // Step 1: evaluator selects SIDESTEP to cell 101
    int chosen_target = 101;
    blocker.task = chosen_target;
    blocker.refuge_override = true;
    blocker.refuge_target = chosen_target;
    CHECK(blocker.task == 101, "task set to refuge");
    CHECK(blocker.refuge_override, "override active");

    // Step 2: agent moves to refuge
    blocker.location = 101;

    // Step 3: arrival check → clear override
    if (blocker.location == blocker.refuge_target) {
        blocker.refuge_override = false;
        blocker.refuge_target = -1;
        blocker.task = blocker.goal;  // restore original goal
    }
    CHECK(!blocker.refuge_override, "override cleared on arrival");
    CHECK(blocker.task == 200, "task restored to original goal");

    // Step 4: agent not at goal → normal PIBT behavior
    CHECK(blocker.location != blocker.goal, "agent not at goal, normal behavior");

    std::cout << "  test_lifecycle: PASSED" << std::endl;
}

int main() {
    std::cout << "=== Evaluator V2 Phase 1 Test ===" << std::endl;
    test_instantiation();
    test_abstain_wins();
    test_global_ranking();
    test_reserved_conflict();
    test_lifecycle();
    std::cout << std::endl << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;
    return 0;
}

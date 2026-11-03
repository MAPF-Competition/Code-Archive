// F1 RED test: the canonical 129-op depth-5 vocabulary + shared op5 types.
//
// This test is the executable spec for src/dp_fork/op5_types.h and
// src/dp_fork/op5_pool.h. It is FRAMEWORK-FREE by design (no SharedEnvironment,
// no boost): the engine takes an injected GridView {rows,cols,walls} and an
// injected heuristic int h(robot,cell), so every fixture is tiny and fast (the
// F3 corridor probe reuses the same interfaces).
//
// Compile (the exact minimal command from the plan; no boost needed):
//   g++ -std=c++17 -I. -Isrc/dp_fork -Iinc -Idefault_planner \
//       tests/op5_pool_test.cpp -o build/scratch_op5_pool && ./build/scratch_op5_pool
//
// Asserts (plan §4.1, §5, F1 RED list):
//   * pool byte-matches kRefPool129, WWWWW == pool()[0], FFFFF == pool()[128];
//   * kNumOps == 129, kOpLen == 5;
//   * effective-depth buckets 17/30/82 at depth 3/4/5 (operations.cpp:168-194);
//   * op expansion legality on a tiny fixture (wall ahead invalidates an
//     FW-first op; rotations never leave the cell; W holds);
//   * OperationTable lookup == expand_op;
//   * candidate order is deterministic and the dist*50-opid tie-break prefers
//     the DEEPER op (higher pool index); ten identical calls identical.
#include <array>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

#include "op5_types.h"
#include "op5_pool.h"

namespace Op5 = DPFork::Op5;

// ---------------------------------------------------------------------------
// The reference string, embedded INDEPENDENTLY here (a second copy of
// tests/epibt_ref_test.cpp:241 kRefPool129) so the byte-match gate compares
// op5_pool::pool() against the vendored winner string, not against itself.
// operations.cpp:71, commit 44950d1b. Index order is load-bearing.
// ---------------------------------------------------------------------------
static const char* kRefPool129 =
    "WWWWW RRWWF RRWFW RWWWF CWWWF RRFWW RRWFF RRFRF RRFCF RWWFW CWWFW "
    "RRFWF WWWWF RWFWW RWWFF CWFWW CWWFF RWFRF RWFCF CWFRF CWFCF RRFFW "
    "WWWFW RFRWF RFCWF RFWWW RWFWF CFRWF CFCWF CFWWW CWFWF RRFFF WWFWW "
    "WWWFF RFRFW RFCFW RFWWF RWFFW CFRFW CFCFW CFWWF CWFFW WWFRF WWFCF "
    "WFRWF WFCWF WFWWW WWFWF RFRFF RFCFF RFWFW RWFFF CFRFF CFCFF CFWFW "
    "CWFFF FRWWF FCWWF FWWWW WFRFW WFCFW WFWWF WWFFW RFFWW RFWFF CFFWW "
    "CFWFF FRWFW FCWFW RFFRF RFFCF CFFRF CFFCF FWWWF WFRFF WFCFF WFWFW "
    "WWFFF RFFWF CFFWF FRFWW FRWFF FCFWW FCWFF FRFRF FRFCF FCFRF FCFCF "
    "FWWFW WFFWW WFWFF RFFFW CFFFW WFFRF WFFCF FRFWF FCFWF FWFWW FWWFF "
    "WFFWF FWFRF FWFCF RFFFF CFFFF FRFFW FCFFW FFRWF FFCWF FFWWW FWFWF "
    "WFFFW FRFFF FCFFF FFRFW FFCFW FFWWF FWFFW WFFFF FFRFF FFCFF FFWFW "
    "FWFFF FFFWW FFWFF FFFRF FFFCF FFFWF FFFFW FFFFF";

static std::vector<std::string> ref_tokens() {
    std::vector<std::string> out;
    std::stringstream ss(kRefPool129);
    std::string tok;
    while (ss >> tok) out.push_back(tok);
    return out;
}

// effective depth per the reference bucket rule (trailing W stripped, >= 3).
static int ref_depth(const std::string& op) {
    int d = static_cast<int>(op.size());
    while (d > 0 && op[d - 1] == 'W') --d;
    return d < 3 ? 3 : d;
}

// Find a pool op by its string, returns its OpId (asserts existence).
static Op5::OpId find_op(const std::string& s) {
    for (Op5::OpId id = 0; id < Op5::kNumOps; ++id) {
        if (Op5::to_string(Op5::pool()[id]) == s) return id;
    }
    assert(false && "op string not in canonical pool");
    return -1;
}

static int cell_of(int cols, int r, int c) { return r * cols + c; }

int main() {
    // --- (1) byte-match against the vendored reference string ----------------
    assert(Op5::kOpLen == 5);
    assert(Op5::kNumOps == 129);
    const auto& pool = Op5::pool();
    assert(static_cast<int>(pool.size()) == 129);

    const std::vector<std::string> ref = ref_tokens();
    assert(ref.size() == 129);
    for (int i = 0; i < 129; ++i) {
        assert(Op5::to_string(pool[i]) == ref[i]);
    }
    assert(Op5::to_string(pool[0]) == "WWWWW");    // reserved default at index 0
    assert(Op5::to_string(pool[128]) == "FFFFF");  // most-forward op last

    // --- (2) effective-depth buckets 17/30/82 --------------------------------
    int b3 = 0, b4 = 0, b5 = 0;
    for (int i = 0; i < 129; ++i) {
        const int d = Op5::effective_depth(pool[i]);
        assert(d == ref_depth(ref[i]));  // op5 matches the reference rule
        if (d == 3) ++b3;
        else if (d == 4) ++b4;
        else if (d == 5) ++b5;
        else assert(false && "unexpected effective depth");
    }
    assert(b3 == 17 && b4 == 30 && b5 == 82);

    // --- (3) op expansion legality on a tiny fixture -------------------------
    // 5x5 open grid, a single wall directly east of the robot.
    const int rows = 5, cols = 5;
    std::vector<int> walls(static_cast<std::size_t>(rows * cols), 0);
    Op5::GridView grid{rows, cols, &walls};
    const int start = cell_of(cols, 2, 1);  // (row 2, col 1), facing East

    // WWWWW holds: valid, every cell == start.
    {
        const Op5::Expansion ex = Op5::expand_op(grid, start, /*ori=*/0, /*op=*/0);
        assert(ex.valid);
        for (int d = 0; d < Op5::kOpLen; ++d) {
            assert(ex.cells[d] == start);   // W holds
            assert(ex.oris[d] == 0);
            assert(ex.edges[d] == 0);       // wait reserves no edge
        }
    }

    // Rotations never leave the cell; a trailing F then moves. RWWWF: rotate CR
    // (East->South), hold thrice, step forward (south).
    {
        const Op5::OpId rwwwf = find_op("RWWWF");
        const Op5::Expansion ex = Op5::expand_op(grid, start, /*ori=*/0, rwwwf);
        assert(ex.valid);
        for (int d = 0; d < 4; ++d) {
            assert(ex.cells[d] == start);   // rotate + waits stay put
            assert(ex.edges[d] == 0);       // rotation/wait reserve no edge
        }
        assert(ex.oris[0] == 1);            // CR from East (0) -> South (1)
        assert(ex.cells[4] == cell_of(cols, 3, 1));  // final F moves south
        assert(ex.edges[4] != 0);           // the forward step reserves an edge
    }

    // A wall directly ahead invalidates an FW-first op. Wall at (2,2).
    {
        walls[static_cast<std::size_t>(cell_of(cols, 2, 2))] = 1;
        const Op5::OpId fffff = find_op("FFFFF");
        const Op5::Expansion ex = Op5::expand_op(grid, start, /*ori=*/0, fffff);
        assert(!ex.valid);                  // first F walks into the wall
        // WWWWW is still valid on the same blocked fixture (no forward step).
        assert(Op5::expand_op(grid, start, /*ori=*/0, /*op=*/0).valid);
        walls[static_cast<std::size_t>(cell_of(cols, 2, 2))] = 0;  // restore
    }

    // Off-grid also invalidates (edge of map): robot at east wall facing East.
    {
        const int edge = cell_of(cols, 2, cols - 1);
        assert(!Op5::expand_op(grid, edge, /*ori=*/0, find_op("FFFFF")).valid);
    }

    // --- (4) OperationTable lookup == expand_op ------------------------------
    {
        const Op5::OperationTable table(grid);
        for (int ori = 0; ori < 4; ++ori) {
            for (Op5::OpId id = 0; id < Op5::kNumOps; ++id) {
                const Op5::Expansion a = table.lookup(start, ori, id);
                const Op5::Expansion b = Op5::expand_op(grid, start, ori, id);
                assert(a.valid == b.valid);
                if (a.valid) {
                    assert(a.cells == b.cells);
                    assert(a.oris == b.oris);
                    assert(a.edges == b.edges);
                }
            }
        }
    }

    // --- (5) candidate order: determinism + dist*50-opid deeper-op tie-break -
    // A larger open grid so every op stays in bounds; h == 0 makes every valid
    // op tie on distance, so the key collapses to -opid and the order must be
    // strictly DESCENDING in opid (the deeper op wins every tie).
    {
        const int R = 11, C = 20;
        std::vector<int> open(static_cast<std::size_t>(R * C), 0);
        Op5::GridView g{R, C, &open};
        const int mid = cell_of(C, 5, 5);
        const Op5::Heuristic h_zero = [](int, int) { return 0; };

        const std::vector<Op5::OpId> ord =
            Op5::candidate_order(g, /*robot=*/0, mid, /*ori=*/0,
                                 /*goal_cell=*/-1, h_zero);
        assert(!ord.empty());
        for (std::size_t i = 1; i < ord.size(); ++i) {
            assert(ord[i - 1] > ord[i]);  // strictly deeper-op-first on ties
        }
        // The highest-index valid op leads; the wait op (0) is last.
        assert(ord.front() == 128);       // FFFFF is valid & deepest here
        assert(ord.back() == 0);          // WWWWW ranks last under h==0

        // Determinism: ten identical calls are byte-identical.
        for (int k = 0; k < 10; ++k) {
            assert(Op5::candidate_order(g, 0, mid, 0, -1, h_zero) == ord);
        }

        // Positive case: a goal to the east makes FFFFF (max progress) rank
        // first under a Manhattan heuristic.
        const int goal = cell_of(C, 5, 15);
        const Op5::Heuristic h_manh = [&](int, int cell) {
            const int r = cell / C, c = cell % C;
            const int gr = goal / C, gc = goal % C;
            return std::abs(r - gr) + std::abs(c - gc);
        };
        const std::vector<Op5::OpId> ord2 =
            Op5::candidate_order(g, 0, mid, 0, goal, h_manh);
        assert(!ord2.empty());
        assert(ord2.front() == 128);      // FFFFF is the unique min-distance op
        // WWWWW must rank strictly behind FFFFF (progress beats waiting).
        std::size_t pos_f = ord2.size(), pos_w = ord2.size();
        for (std::size_t i = 0; i < ord2.size(); ++i) {
            if (ord2[i] == 128) pos_f = i;
            if (ord2[i] == 0) pos_w = i;
        }
        assert(pos_f < pos_w);
    }

    std::puts("op5_pool_test: ALL PASS");
    return 0;
}

#pragma once
// atlas::GoalDistance -- the CELL distance-to-goal oracle the joint layer ranks with.
// Framework-FREE: standard library + atlas headers only.
//
// WHY IT EXISTS (measured). PIBT ranks a robot's candidate NEXT CELLS by how far each
// leaves it from its errand. With a Manhattan bound that ranking is wrong wherever a
// wall stands between the robot and the goal: the robot walks into the wall's face,
// the cell behind it scores best, and it never rounds the corner. The reference
// implementation this planner is measured against uses a real graph distance for
// exactly this reason.
//
// HOW (the shape the start-kit's own reference heuristic uses, and the one that
// actually survives a 3.4M-cell map). A full backward field per goal is 13.8 MB on
// iron and there are thousands of goals -- the known 20 GB cache blow-up. So the field
// is built LAZILY: a backward BFS from the goal keeps its frontier alive between calls
// and expands only until the queried cell is settled. A robot 20 cells from its errand
// therefore pays for ~20 cells of field, not for the map. Fields are kept in a bounded
// LRU: on eviction the memory is simply reclaimed and the next query rebuilds what it
// needs.
//
// DETERMINISM: BFS from a fixed source over a fixed 4-neighbourhood order is a pure
// function of the map; the LRU never changes an ANSWER, only whether it was cached.
#include <cstddef>
#include <deque>
#include <functional>
#include <list>
#include <memory>
#include <unordered_map>
#include <vector>

#include "geom/box_motion.h"  // GridView
#include "route/edge_price.h"   // EdgePriceSnapshot: the quantized congestion price
#include "route/lane_field.h"  // LaneField (N5b)

namespace atlas {

class GoalDistance {
public:
    // Above this many cells the exact field is NOT used at all. The reference planner
    // makes the same switch for the same reason: a backward field on a 3.4M-cell map is
    // both a memory cliff and a deadline cliff, and the query pattern (a fresh errand
    // per robot per window) defeats the cache. MEASURED without this switch: orz
    // (978k cells) burned the planning window inside the BFS -- busy_after_deadline
    // went to 70 and the peak RSS to 1.1 GB, while throughput FELL. Above the
    // threshold the caller is told so (see exact()) and ranks with its own bound.
    static constexpr long long kLargeMapCells = 250000;

    // N5b: BAKE THE LANES INTO THE DISTANCE.
    //
    // Two mechanisms have now failed the same way. A congestion price added to the ROUTE
    // while PIBT ranked by an unpriced FIELD lost six times out of six; a lane penalty added
    // to PIBT's LOCAL step while the field knew nothing about lanes collapsed fulfill from
    // 470 tasks to 71 and made contention WORSE. Both are the same mistake: a local cost the
    // global objective does not share, so the robot ends up fighting its own route.
    //
    // The fix is not to push harder in the local ranking. It is to put the cost in the
    // DISTANCE, where the local ranking already reads it. A field grown over the
    // lane-weighted graph makes "descend the field" and "respect the lane" the SAME
    // instruction, and there is nothing left to disagree.
    //
    // The field is then a Dijkstra rather than a BFS -- a wrong-way step costs more than one
    // -- so the frontier is a priority queue instead of a deque. Everything else, the lazy
    // growth and the LRU and the budget, is unchanged.
    // ---------------------------------------------------------------------------- P3 EPOCHS --
    // THE FIELD IS NEVER UPDATED IN PLACE. A price epoch is a NEW set of fields, built against a
    // NEW immutable snapshot, in a SECOND BANK -- and the banks are switched atomically, at a
    // planning boundary, only once enough of the goals the fleet is actually chasing have been
    // warmed.
    //
    // Anything less falls over in one of two ways, and both are bugs this repo has already paid
    // for. Mutate a field under a live price and a robot's five candidate cells get scored against
    // two different worlds -- the ranking is then not a ranking of anything. Rebuild synchronously
    // and the rebuild lands inside the planning window, which is precisely how the lanes came to
    // cross the hard deadline 14 times.
    //
    // So: accumulate -> seal -> prewarm (off the critical path, in parallel) -> COVERAGE GATE ->
    // switch. If coverage is not met the OLD epoch simply continues, which is always correct: a
    // stale price is a price, and a torn one is not.
    void begin_epoch(std::shared_ptr<const EdgePriceSnapshot> sealed_price, long long epoch) {
        warm_price_ = std::move(sealed_price);
        warm_epoch_ = epoch;
        warm_fields_.clear();
        warm_lru_.clear();
        warming_ = true;
    }
    bool warming() const { return warming_; }
    long long epoch() const { return epoch_; }
    long long warm_epoch() const { return warm_epoch_; }

    // The prewarm's OWN budget, for the window. It is NOT the planner's.
    //
    // It used to be. Both spent `budget_`, so every cell the prewarm settled was a cell the fleet's
    // own distance queries could not have -- and the SHADOW arm caught it: with the price sealed at
    // zero, so that every decision was bit-identical to price-off, random still went 217 -> 208.
    // The machinery was starving the planner to warm a price nobody had asked for yet. That is
    // exactly the observer effect arm B exists to detect, and it would have been attributed to
    // congestion.
    void begin_prewarm_window(long long budget) { prewarm_budget_ = budget; }
    long long prewarm_budget_left() const { return prewarm_budget_; }

    // Settle ONE goal's field in the WARMING bank -- and RESUME one that ran out of budget.
    //
    // It used to return the moment the field EXISTED. A field that hit the budget mid-build was
    // therefore never touched again: exhausted stayed false, it never counted toward coverage, and
    // on a map big enough that the first pass could not finish, the gate could NEVER be met and the
    // epoch would never switch. The mechanism would have measured null and looked like a null.
    // `slice` is the MOST expansions this one call may spend. It is a slice, not a licence: the
    // prewarm must be able to stop in the middle of a field and pick it up next window, because on
    // fulfill there are ~2,000 distinct goals over 70,000 cells and settling them all is not
    // something any window can pay for. That is why the field is lazy in the first place.
    //
    // AND IT MUST NEVER OVERRUN. Checking a deadline only BEFORE starting a goal is not a check:
    // one goal's full settle on fulfill is bigger than the whole window. The SHADOW arm proved it
    // -- with every price sealed to zero, so that not one decision changed, the fleet still crossed
    // the hard deadline 7 times, which means the machinery, not the price, was doing it. A slice is
    // what makes the prewarm interruptible; the caller's deadline is what makes it safe.
    void prewarm(int goal, long long slice) {
        if (!warming_ || goal < 0 || goal >= grid_.rows * grid_.cols) return;
        if (slice <= 0 || prewarm_budget_ <= 0) return;
        const auto it = warm_fields_.find(goal);
        if (it != warm_fields_.end() && it->second.exhausted) return;   // done, not merely present
        const long long saved_budget = budget_;
        const std::shared_ptr<const EdgePriceSnapshot> saved_born = born_price_;
        const long long saved_born_epoch = born_epoch_;
        born_price_ = warm_price_;          // a field born in the warming bank belongs to the NEW epoch
        born_epoch_ = warm_epoch_;
        budget_ = std::min(slice, prewarm_budget_);
        const long long allowed = budget_;
        Field& f = warm_field_of(goal);
        (void)expand_until(f, -1);          // -1: settle as far as the slice allows
        prewarm_budget_ -= (allowed - budget_);
        budget_ = saved_budget;
        born_price_ = saved_born;
        born_epoch_ = saved_born_epoch;
    }

    // HOW MUCH OF THE FLEET'S WORK THE NEW EPOCH CAN ALREADY ANSWER -- IN CELLS, NOT IN COUNTS.
    //
    // A goal is ready when every cell the fleet ACTUALLY ASKED its field about, in the epoch we are
    // leaving, is SETTLED in the warming one. The previous version compared field SIZES, and two
    // fields can settle the same NUMBER of cells with not one in common -- so a warming field that
    // had explored a completely different region counted as ready, and the fleet would have been
    // switched onto a field that could not answer a single question it was about to be asked. And a
    // goal with no active field at all needed size >= 0, so a bare SEED counted as covered.
    bool warm_ready(int goal) const {
        const auto w = warm_fields_.find(goal);
        if (w == warm_fields_.end()) return false;
        if (w->second.exhausted) return true;
        const auto a = fields_.find(goal);
        if (a == fields_.end() || a->second.demand.empty()) return false;
        for (const int cell : a->second.demand) {
            const auto it = w->second.dist.find(cell);
            if (it == w->second.dist.end() || !is_settled(it->second)) return false;
        }
        return true;
    }

    double warm_coverage(const std::vector<int>& active_goals) const {
        if (!warming_ || active_goals.empty()) return 0.0;
        std::size_t have = 0;
        for (const int g : active_goals) {
            if (warm_ready(g)) ++have;
        }
        return static_cast<double>(have) / static_cast<double>(active_goals.size());
    }

    long long epoch_of(int goal) const {
        const auto it = fields_.find(goal);
        return it == fields_.end() ? 0 : it->second.epoch;
    }
    long long goals_switched() const { return goals_switched_; }

    // IS THIS GOAL ALREADY IN THE NEW EPOCH? Once a goal has been SWAPPED it leaves the warm bank,
    // so warm_ready() goes back to false for it -- and coverage, measured on warm_ready alone,
    // could therefore never rise: every goal that arrived immediately stopped counting, and the
    // prewarm went on re-warming goals that were already done. Coverage is "in the new epoch",
    // which is warm_ready OR already landed.
    bool at_epoch(int goal, long long epoch) const {
        const auto it = fields_.find(goal);
        return it != fields_.end() && it->second.epoch == epoch;
    }
    bool in_new_epoch(int goal) const {
        return at_epoch(goal, warm_epoch_) || warm_ready(goal);
    }
    // How many cells the fleet has actually asked THIS goal's field about.
    long long demand_of(int goal) const {
        const auto it = fields_.find(goal);
        return it == fields_.end() ? 0 : static_cast<long long>(it->second.demand.size());
    }
    // THE REAL COST OF REBUILDING THIS GOAL'S FIELD IN A NEW EPOCH: the cells the ACTIVE field has
    // actually had to settle in order to answer what it was asked. Not an estimate, not a
    // multiplier -- the work already done, which is exactly the work a new epoch must redo.
    long long settled_cells_of(int goal) const {
        const auto it = fields_.find(goal);
        return it == fields_.end() ? 0 : static_cast<long long>(it->second.dist.size());
    }

    // THE SWAP, PER GOAL. A goal whose warming field can answer what the fleet ASKED moves to the
    // new epoch; every other one keeps the field AND the price it already had.
    //
    // Replacing the whole bank threw away every field the fleet had not had time to rewarm -- a
    // cache paid for over many windows -- and forced them rebuilt from nothing in the window right
    // after the switch. That is a decision change even in the SHADOW arm, where every price is
    // zero: the distances would be the same, but the field is no longer there to give them.
    //
    // Two goals may now sit in different epochs, and that is fine: the certificate owns safety, and
    // a price epoch is not a correctness condition. What may never happen is one ROBOT's five
    // candidate cells being scored against two different worlds -- and they cannot be, because they
    // are all queries about ONE goal, answered by ONE field, built with ONE price.
    void commit_ready(const std::vector<int>& demanded) {
        if (!warming_) return;
        // RECLAIM THE GOALS THAT HAVE GONE. A warm field for a goal that has left the fleet is
        // worth nothing -- and it was worth WORSE than nothing: commit_ready swapped only the
        // ACTIVE goals and never removed the rest, so end_epoch_if_drained() waited for a bank that
        // could never empty. The epoch never ended, a new one could never start, and the price froze
        // at whatever it was. A departed goal was pinning the whole mechanism open.
        for (auto it = warm_fields_.begin(); it != warm_fields_.end();) {
            bool still_wanted = false;
            for (const int g : demanded) {
                if (g == it->first) { still_wanted = true; break; }
            }
            if (still_wanted) {
                ++it;
            } else {
                warm_lru_.erase(it->second.lru);
                it = warm_fields_.erase(it);
            }
        }
        int moved = 0;
        for (const int g : demanded) {
            if (!warm_ready(g)) continue;
            const auto w = warm_fields_.find(g);
            if (w == warm_fields_.end()) continue;
            Field carried = std::move(w->second);
            carried.epoch = warm_epoch_;
            carried.price = warm_price_;
            warm_fields_.erase(w);

            Field& live = field_in(fields_, lru_, g);
            carried.demand = live.demand;   // the demand belongs to the GOAL, not to an epoch
            carried.lru = live.lru;         // and so does its place in the cache
            live = std::move(carried);
            ++moved;
        }
        goals_switched_ += moved;
        if (moved > 0) ++epochs_committed_;
        // The NEXT new field is born into this epoch too, so a goal the fleet meets for the first
        // time after the switch does not silently come back in the old world.
        born_price_ = warm_price_;
        born_epoch_ = warm_epoch_;
    }

    // Give up on this epoch: everything the fleet holds stays exactly as it was.
    void abandon_epoch() {
        warm_price_.reset();
        warm_fields_.clear();
        warm_lru_.clear();
        warming_ = false;
        ++epochs_abandoned_;
    }
    // The epoch is DONE once nothing is left to warm -- every goal that could move has moved.
    void end_epoch_if_drained() {
        if (warming_ && warm_fields_.empty()) {
            warm_price_.reset();
            warming_ = false;
        }
    }
    std::shared_ptr<const EdgePriceSnapshot> active_price() const { return born_price_; }
    long long epochs_committed() const { return epochs_committed_; }
    long long epochs_abandoned() const { return epochs_abandoned_; }
    long long field_bytes() const {
        long long b = 0;
        for (const auto& kv : fields_) b += static_cast<long long>(kv.second.dist.size()) * 8;
        for (const auto& kv : warm_fields_) b += static_cast<long long>(kv.second.dist.size()) * 8;
        return b;
    }

    // For tests and for the driver's first epoch: install a sealed price directly.
    void set_price(std::shared_ptr<const EdgePriceSnapshot> price) {
        born_price_ = std::move(price);
        fields_.clear();
        lru_.clear();
    }

    void set_lanes(const LaneField* lanes, int penalty) {
        lanes_ = lanes;
        lane_penalty_ = penalty > 0 ? penalty : 0;
        fields_.clear();     // every cached field was grown on the OLD weights
        lru_.clear();
    }
    // A map with NO LANES must behave EXACTLY as it did before -- same BFS, same tie-breaks,
    // same cost. Testing only the penalty made a lane-free map (maze has zero lane cells: it
    // is a tree, and every corridor in a tree is a bridge) switch to the weighted frontier
    // anyway, paying the whole cost of a mechanism that was not even engaged. It measured
    // -11.6% for nothing.
    bool lanes_active() const {
        return lanes_ != nullptr && lane_penalty_ > 0 && !lanes_->empty();
    }
    // The field is WEIGHTED (a Dial) when any term above 1 can appear on an edge. With neither
    // lanes nor a price it is a plain BFS again, on its own code path, and a map that has neither
    // is byte-identical to the unpriced planner -- which is the property that made maze and
    // iron-mini measure EXACTLY +0.0%, and which must survive this node.
    bool weighted() const { return lanes_active() || price_active(); }
    bool price_active() const {
        return cur_price_ && cur_price_->pmax() > 0 && !cur_price_->empty();
    }

    // `max_fields` bounds how many goals keep a live field (LRU).
    explicit GoalDistance(GridView grid, std::size_t max_fields = 512)
        : grid_(grid),
          cells_(static_cast<std::size_t>(grid.rows) * grid.cols),
          max_fields_(max_fields == 0 ? 1 : max_fields),
          exact_(static_cast<long long>(cells_) <= kLargeMapCells) {}

    // Whether this oracle answers with a REAL graph distance. False on a large map:
    // the caller must then rank with an admissible bound of its own, and must do so for
    // EVERY candidate of a robot, never mixing the two in one ranking.
    bool exact() const { return exact_; }

    // Distance in CELLS from `cell` to `goal` over free cells (4-connected).
    //   kUnreachable  no path exists;
    //   kUnknown      the expansion budget ran out before the cell was settled -- the
    //                 caller must fall back to its own bound for the WHOLE robot, so the
    //                 five candidates stay comparable.
    // goal < 0 answers 0 (no demand).
    static constexpr int kUnreachable = 1 << 29;
    static constexpr int kUnknown = (1 << 29) + 1;

    // The per-window expansion budget. A field is grown LAZILY, but on a busy fleet the
    // FIRST query for each of hundreds of fresh errands can still add up to more cells
    // than the planning window can afford -- that is what pushed fulfill's
    // busy_after_deadline to 112. The budget is a hard ceiling for the window: once it
    // is gone, queries answer kUnknown instead of expanding, and the planner ranks with
    // its bound. Nothing is ever left half-expanded in a way that changes an ANSWER --
    // a settled cell stays settled and the frontier resumes next window.
    // A BUDGET IS NOT A CLOCK, and this planner keeps learning that the hard way.
    //
    // The field has always been bounded in EXPANSIONS. That bounds the WORK, not the TIME, and the
    // two part company the moment an expansion gets expensive: the weighted frontier crossed the
    // hard deadline while sitting well inside its expansion budget, and so did the price prewarm,
    // in the SHADOW arm, where not one decision changed. Both were "bounded" and both overran.
    //
    // So the field polls an injected clock INSIDE the expansion. Injected, because a wall clock in
    // a unit test is a flake generator; polled every kClockPollEvery expansions, because polling
    // every single one costs more than the work does; and it returns kUnknown, because a caller
    // handed a half-built answer cannot tell it from a real one.
    static constexpr long long kClockPollEvery = 256;

    void set_clock(std::function<long long()> clock) { clock_ = std::move(clock); }
    void set_expansion_deadline(long long at_ms) { deadline_at_ = at_ms; }
    void clear_expansion_deadline() { deadline_at_ = -1; }

    bool out_of_time() {
        if (deadline_at_ < 0 || !clock_) return false;
        return clock_() >= deadline_at_;
    }

    void begin_window(long long expansion_budget) { budget_ = expansion_budget; }
    long long budget_left() const { return budget_; }

    int distance(int goal, int cell) {
        if (goal < 0) return 0;
        if (!exact_) return kUnknown;
        if (cell < 0 || static_cast<std::size_t>(cell) >= cells_) return kUnreachable;
        Field& f = field_of(goal);
        note_demand(f, cell);
        const auto it = f.dist.find(cell);
        // ONLY A SETTLED ENTRY IS AN ANSWER. A discovered one is a tentative upper bound, and
        // handing it back is how a weighted field lies.
        if (it != f.dist.end() && is_settled(it->second)) return value_of(it->second);
        if (f.exhausted) {
            return it != f.dist.end() ? value_of(it->second) : kUnreachable;
        }
        if (budget_ <= 0) return kUnknown;      // out of budget: the caller falls back
        return expand_until(f, cell);
    }

    // THE SHORTEST PATH, STRAIGHTENED. Descend the settled field from `cell` to the goal.
    // The field is already built -- this costs O(path length), not another search, and it
    // is what makes a per-window route refresh affordable at all (an oriented A* per robot
    // per window searches 4x the state space and simply eats the deadline: measured, it
    // took random from 944 tasks to 794).
    //
    // AND IT PREFERS TO GO STRAIGHT. A shortest path is not unique, and a greedy descent
    // that takes any neighbour one step closer will zig-zag toward a diagonal errand --
    // east, north, east, north -- and every zig is a ROTATION, three ticks long, closing
    // nothing. MEASURED: atlas turns once every 3 forward moves; the incumbent, which
    // commits to an A* line, turns once every 12. Continuing in the direction the robot is
    // already facing costs nothing here and is the whole difference.
    //
    // Returns an empty path when the field cannot answer (large map, exhausted budget, or
    // unreachable) -- never a guess.
    std::vector<int> shortest_path(int goal, int cell, int orientation,
                                   int max_len = 1 << 20) {
        std::vector<int> path;
        if (!exact_ || goal < 0) return path;
        int cur = cell;
        int dir = orientation;
        int d = distance(goal, cur);
        if (d == kUnknown || d >= kUnreachable) return path;
        path.push_back(cur);
        int nb[4];
        int n = 0;
        while (cur != goal && static_cast<int>(path.size()) < max_len) {
            neighbours(cur, nb, n);
            int best = -1;
            int best_dir = dir;
            bool best_straight = false;
            for (int k = 0; k < n; ++k) {
                const int nc = nb[k];
                if (!free_cell(nc)) continue;
                const int nd = distance(goal, nc);
                if (nd == kUnknown || nd >= kUnreachable || nd != d - 1) continue;
                const int step_dir = direction_of(cur, nc);
                const bool straight = (step_dir == dir);
                // Prefer the straight continuation; otherwise take the first legal
                // descent in the fixed neighbour order, which keeps this deterministic.
                if (best < 0 || (straight && !best_straight)) {
                    best = nc;
                    best_dir = step_dir;
                    best_straight = straight;
                }
            }
            if (best < 0) break;   // the field disagrees with itself: stop, never guess
            cur = best;
            dir = best_dir;
            --d;
            path.push_back(cur);
        }
        return path.back() == goal ? path : std::vector<int>{};
    }

    long long fields_built() const { return fields_built_; }
    long long cells_expanded() const { return cells_expanded_; }

private:
    // DISCOVERED IS NOT SETTLED, AND THE STORED VALUE NOW SAYS WHICH.
    //
    // In an unweighted BFS the two are the same thing -- first discovery IS the shortest path, and
    // that is the whole point of a BFS. In a WEIGHTED field they are not: a cell is DISCOVERED with
    // a tentative upper bound, and a cheaper way to it may still be sitting in the frontier. It is
    // SETTLED only when it comes off that frontier as the cheapest thing on it.
    //
    // distance() used to answer the moment the entry EXISTED, reaching straight past the
    // expand_until() that had just explained this at length. So every weighted field in this
    // planner could return a distance that was simply too large, and PIBT ranked its five candidate
    // cells with exactly that number. The one-way lanes are a weighted field. They shipped, at
    // 2.51x, on a field that sometimes lied.
    //
    // Distances live well under 2^29 (kUnknown is 2^29+1), so the flag is free.
    static constexpr int kSettled = 1 << 30;
    static bool is_settled(int stored) { return (stored & kSettled) != 0; }
    static int value_of(int stored) { return stored & ~kSettled; }

    struct Field {
        // WHAT THE FLEET IS ASKING THIS FIELD *NOW*. Not what it ever asked.
        //
        // This was append-only and capped at 64, and carried across epochs -- so a goal's demand
        // was every cell any robot had ever asked about it, pinned at the first 64. On fulfill it
        // came out at 59.6 of a possible 64: not a measurement of what the fleet needs, but the
        // shape of a container overflowing. And it made a new epoch rebuild the whole path a robot
        // had already finished walking, to answer a question nobody would ask again.
        //
        // It is now the CURRENT generation's demand: the previous window's is what a warming field
        // must be able to answer, because that is what the fleet will ask again.
        std::vector<int> demand;        // the last COMPLETE generation's queries: the bar to clear
        std::vector<int> demand_now;    // the generation in progress
        // THE EPOCH AND THE PRICE THIS FIELD WAS BUILT WITH, owned by the field. The swap is
        // therefore PER GOAL: a ready goal moves, an unready one keeps the field the fleet has
        // already paid for over many windows.
        long long epoch = 0;
        std::shared_ptr<const EdgePriceSnapshot> price;
        std::deque<int> open;                    // live BFS frontier (goal-rooted, unweighted)
        // The WEIGHTED frontier is a DIAL, not a heap and certainly not a scan. See
        // expand_until(). Buckets are indexed by (distance mod kDialBuckets); the cursor only
        // ever moves forward, and every live key is within one max-edge-weight of it.
        std::vector<std::vector<int>> dial;
        long long dial_cur = 0;                  // the distance the dial is currently serving
        long long dial_live = 0;                 // entries still in the buckets (stale included)
        std::unordered_map<int, int> dist;       // best known distance (settled on POP)
        bool exhausted = false;                  // the whole component is settled
        std::list<int>::iterator lru;            // position in lru_
    };

    // Dial's algorithm needs one bucket per distinct edge cost, plus one. Every edge here costs
    // 1 (with the flow) or 1 + lane_penalty (against it), so the live keys always lie in
    // [cursor, cursor + max_edge]. The buckets are reused cyclically, so this is the whole
    // memory cost of the weighted frontier -- a handful of vectors, not a map-sized anything.
    // Dial's ring is ONE WIDER than the largest possible edge cost. Every term of that cost is a
    // small bounded non-negative integer -- 1 for the step, the lane bias, and the CLAMPED price --
    // which is precisely why the ring can be this small, and why a weighted field costs what a BFS
    // costs. An unbounded price term would make this the size of the map.
    int max_edge_cost() const { return 1 + lane_penalty_ + price_max(); }
    int dial_buckets() const { return 1 + max_edge_cost(); }
    // THE PRICE OF THE FIELD BEING EXPANDED, NOT OF "THE BANK". With a per-goal swap there IS no
    // single active price -- two goals can sit in different epochs -- so the only price that means
    // anything here is the one the field in front of us was built with.
    int price_max() const { return cur_price_ ? cur_price_->pmax() : 0; }

    bool free_cell(int c) const {
        return (*grid_.map)[static_cast<std::size_t>(c)] != 1;
    }

    // The direction (east/south/west/north) of the step from `a` to the ADJACENT cell `b`.
    int direction_of(int a, int b) const {
        const int diff = b - a;
        if (diff == 1) return 0;              // east
        if (diff == grid_.cols) return 1;     // south
        if (diff == -1) return 2;             // west
        if (diff == -grid_.cols) return 3;    // north
        return -1;
    }

    // The 4-neighbourhood in a FIXED order (east, south, west, north), row-wrap safe.
    void neighbours(int c, int* out, int& n) const {
        const int cols = grid_.cols;
        const int row = c / cols;
        const int col = c % cols;
        n = 0;
        if (col + 1 < cols) out[n++] = c + 1;
        if (row + 1 < grid_.rows) out[n++] = c + cols;
        if (col - 1 >= 0) out[n++] = c - 1;
        if (row - 1 >= 0) out[n++] = c - cols;
    }

    // The two banks share this, parameterised by which map/lru they live in -- so a warming field
    // is seeded and evicted exactly like an active one, and there is no second implementation to
    // drift.
    Field& field_in(std::unordered_map<int, Field>& fields, std::list<int>& lru, int goal) {
        const auto it = fields.find(goal);
        if (it != fields.end()) {
            lru.splice(lru.begin(), lru, it->second.lru);
            return it->second;
        }
        if (fields.size() >= max_fields_) {
            const int victim = lru.back();
            lru.pop_back();
            fields.erase(victim);
        }
        Field& f = fields[goal];
        lru.push_front(goal);
        f.lru = lru.begin();
        f.price = born_price_;      // a new field is born into the LATEST sealed epoch
        f.epoch = born_epoch_;
        if (goal >= 0 && static_cast<std::size_t>(goal) < cells_ && free_cell(goal)) {
            f.dist[goal] = 0;
            f.open.push_back(goal);
        } else {
            f.exhausted = true;  // a walled goal reaches nothing
        }
        ++fields_built_;
        return f;
    }
    Field& warm_field_of(int goal) { return field_in(warm_fields_, warm_lru_, goal); }

public:
    // ONE PLANNING GENERATION HAS ENDED. What the fleet asked in it becomes the bar a warming field
    // must clear -- and what it asked BEFORE that is forgotten, because the fleet has moved.
    void end_generation() {
        for (auto& kv : fields_) {
            if (!kv.second.demand_now.empty()) {
                kv.second.demand = std::move(kv.second.demand_now);
            }
            kv.second.demand_now.clear();
        }
    }

    // THE HONEST COST OF A NEW EPOCH FOR THIS GOAL: the expansions needed to answer the demand the
    // fleet has RIGHT NOW. Not dist.size() -- that is every cell the field has ever grown to, plus
    // the tentative entries a weighted frontier discovered and never settled. It is the size of the
    // PAST, and reporting it as the cost of the FUTURE is what produced 26.1M cells of "epoch work"
    // on fulfill, and the 460-window estimate, and a KILL that was not true.
    //
    // The cost of settling a demanded cell is the ball of cells nearer to the goal than it is --
    // which, for a robot standing next to its errand, is one.
    long long rebuild_cost_of(int goal) const {
        const auto it = fields_.find(goal);
        if (it == fields_.end()) return 0;
        long long worst = 0;
        for (const int cell : it->second.demand) {
            const auto d = it->second.dist.find(cell);
            if (d == it->second.dist.end() || !is_settled(d->second)) continue;
            const long long v = value_of(d->second);
            if (v > worst) worst = v;
        }
        // A Dijkstra to distance D settles everything nearer than D. On an open grid that is a
        // diamond of ~2*D^2 cells; the corridor case is ~D. Take the corridor bound: the estimate
        // is here to tell 2x from 200x, and at 200x no constant matters.
        return worst;
    }

private:

    // The cells the fleet asked THIS field about -- bounded and deduped. A robot asks about its own
    // cell and four neighbours, and the same cells come back window after window, so the set stays
    // tiny. It is the only honest definition of "this field can answer what we need".
    static constexpr std::size_t kMaxDemand = 64;
    void note_demand(Field& f, int cell) {
        if (f.demand_now.size() >= kMaxDemand) return;
        for (const int c : f.demand_now) {
            if (c == cell) return;
        }
        f.demand_now.push_back(cell);
    }

    Field& field_of(int goal) {
        const auto it = fields_.find(goal);
        if (it != fields_.end()) {
            lru_.splice(lru_.begin(), lru_, it->second.lru);  // touch
            return it->second;
        }
        if (fields_.size() >= max_fields_) {
            const int victim = lru_.back();
            lru_.pop_back();
            fields_.erase(victim);
        }
        Field& f = fields_[goal];
        lru_.push_front(goal);
        f.lru = lru_.begin();
        if (goal >= 0 && static_cast<std::size_t>(goal) < cells_ && free_cell(goal)) {
            f.dist[goal] = 0;
            f.open.push_back(goal);
        } else {
            f.exhausted = true;  // a walled goal reaches nothing
        }
        ++fields_built_;
        return f;
    }

    // Grow the goal's field until `target` is settled, the component is exhausted, or
    // the window's expansion budget runs out (then kUnknown: the caller falls back).
    // The field is grown BACKWARD from the goal. An edge (nc -> c) in the forward direction
    // is what a robot standing at `nc` would traverse to get to `c`, so the lane cost is the
    // cost of LEAVING nc heading toward c -- which is what the robot will actually pay.
    // THE EDGE COST -- one step, plus the lane bias, plus the CONGESTION PRICE.
    //
    // All three are small non-negative integers, and they are summed, not multiplied: the field is
    // a Dial and its ring is one wider than this. The price is the reason the field is priced at
    // all: PIBT ranks CELLS by this field, so this is the ONLY place a congestion cost can reach a
    // decision here (route-following lost to field-descent in six variants), and it is the same
    // place the lane cost had to go before it worked (-85% as a local PIBT surcharge, +151% here).
    long long edge_cost(int from_forward, int to_forward) const {
        const int diff = to_forward - from_forward;
        int dir = -1;
        if (diff == 1) dir = 0;
        else if (diff == grid_.cols) dir = 1;
        else if (diff == -1) dir = 2;
        else if (diff == -grid_.cols) dir = 3;
        if (dir < 0) return 1;
        long long c = 1;
        if (lanes_ != nullptr && lane_penalty_ > 0) {
            c += lanes_->cost(from_forward, dir, lane_penalty_);
        }
        if (cur_price_) {
            // price_unexcluded, and the name is the point. THIS IS A FIELD: one field answers
            // every robot heading to this goal (see the class comment), so there is no "the robot
            // that is asking" and nothing to subtract. Calling the self-excluding overload with a
            // null self would be the same arithmetic, but it would read like an omission. It is a
            // CHOICE, forced by the shape of the object, and the field is the reason atlas cannot
            // hold the reference's invariant without a per-robot search.
            c += cur_price_->price_unexcluded(from_forward, to_forward, dir);
        }
        return c;
    }

    int expand_until(Field& f, int target) {
        // The field's OWN price is what this expansion is priced by. Per-goal epochs mean there is
        // no global "current" price to reach for, and reaching for one is how a field gets built
        // half in one world and half in another.
        cur_price_ = f.price;
        int nb[4];
        int n = 0;
        // NO LANES: the graph is unweighted, first discovery IS the shortest, and a plain BFS
        // deque is exactly right. This is the path 5 of the 6 maps take.
        if (!weighted()) return expand_bfs(f, target, nb, n);

        // LANES: the graph is WEIGHTED, so the frontier must pop the cheapest.
        //
        // IT USED TO DO THAT WITH A LINEAR SCAN -- and the comment that stood here said "a
        // linear scan is O(|open|) per expansion, i.e. quadratic in the field... so: heap." It
        // then did the scan anyway, and erased from the middle of a deque, which is another
        // O(|open|). The heap was never written.
        //
        // It cost exactly what the comment predicted, on the one map the lanes actually fire
        // on: fulfill's planning latency went 172ms -> 1733ms and the planner CROSSED THE HARD
        // DEADLINE 14 times in 291 cycles. The lanes' +63.6% was being part-funded with time the
        // evaluation host does not give you. It passed every unit test and every local sweep,
        // and it was caught by a deadline gate written the same afternoon.
        //
        // A HEAP IS STILL THE WRONG ANSWER. Every edge here costs 1 (with the flow) or
        // 1 + lane_penalty (against it) -- small, bounded integers -- and for that Dial's
        // algorithm gives O(1) push and O(1) pop with no comparisons at all. The frontier is a
        // ring of (2 + penalty) buckets; the cursor only moves forward; every live key sits
        // within one max-edge-weight of it, which is precisely why the ring can be that small.
        // It is as fast as the BFS it replaces.
        if (f.dial.empty()) f.dial.assign(static_cast<std::size_t>(dial_buckets()), {});
        const int B = dial_buckets();

        // Migrate a frontier that was seeded (or left) by the BFS path.
        while (!f.open.empty()) {
            const int c = f.open.front();
            f.open.pop_front();
            const auto it = f.dist.find(c);
            if (it == f.dist.end()) continue;
            const int dv = value_of(it->second);
            f.dist[c] = dv;                       // TENTATIVE again: the weighted graph must settle
            f.dial[static_cast<std::size_t>(dv % B)].push_back(c);
            ++f.dial_live;
            if (dv < f.dial_cur) f.dial_cur = dv;
        }

        while (f.dial_live > 0) {
            if (budget_ <= 0) return kUnknown;
            if (++since_poll_ >= kClockPollEvery) {
                since_poll_ = 0;
                if (out_of_time()) return kUnknown;   // a half-built answer is not an answer
            }

            // Advance to the next non-empty bucket. Bounded: with a max edge weight of
            // (1 + penalty + Pmax), no live key is more than that far ahead of the cursor.
            while (f.dial[static_cast<std::size_t>(f.dial_cur % B)].empty()) ++f.dial_cur;

            std::vector<int>& bucket = f.dial[static_cast<std::size_t>(f.dial_cur % B)];
            const int c = bucket.back();
            bucket.pop_back();
            --f.dial_live;

            const auto dit = f.dist.find(c);
            if (dit == f.dist.end()) continue;
            if (is_settled(dit->second)) continue;              // already popped: a stale copy
            const int dc = value_of(dit->second);
            // A STALE ENTRY. A cell can be pushed more than once and the cheaper push wins; the
            // expensive copies are still sitting in later buckets. Skip them WITHOUT spending
            // budget -- they are not expansions.
            if (static_cast<long long>(dc) != f.dial_cur) continue;

            // SETTLED. It came off the frontier as the cheapest thing on it, and only now is its
            // distance the SHORTEST one. Before this moment the stored value was an upper bound,
            // and distance() must never have answered from it.
            dit->second = dc | kSettled;

            ++cells_expanded_;
            --budget_;

            // A CELL LEAVES THE FRONTIER EXACTLY ONCE, SO IT MUST DISCOVER ITS NEIGHBOURS BEFORE
            // IT IS ALLOWED TO ANSWER. Returning here -- with `c` already popped and its
            // neighbours never pushed -- deletes them from the search FOREVER, and the ONE cell
            // that can reach this branch is the SOURCE (every other target is answered at
            // DISCOVERY, below). So `distance(g, g)` on a fresh field used to pop the goal,
            // answer 0, and leave the frontier EMPTY: the next query exhausted the field and
            // every reachable cell in the map came back kUnreachable. MEASURED on a 4x5 fixture:
            // d(8,8) then d(8,7) returned 536870912 where d(8,7) alone returns 1. PIBT ranks a
            // robot's four neighbours BEFORE its own cell, so a robot standing next to its errand
            // asks exactly this question first -- and kUnreachable is not kUnknown, so the
            // Manhattan fallback never fires and the whole fleet heading to that errand ranks
            // every candidate as equally infinite.
            neighbours(c, nb, n);
            for (int k = 0; k < n; ++k) {
                const int nc = nb[k];
                if (!free_cell(nc)) continue;
                // BACKWARD field: the robot travels nc -> c, so it pays to LEAVE nc.
                const int nd = dc + static_cast<int>(edge_cost(nc, c));
                const auto it = f.dist.find(nc);
                if (it != f.dist.end()) {
                    if (is_settled(it->second)) continue;       // done: nothing can improve it
                    if (value_of(it->second) <= nd) continue;   // we already knew a cheaper way
                    it->second = nd;
                } else {
                    f.dist[nc] = nd;
                }
                f.dial[static_cast<std::size_t>(nd % B)].push_back(nc);
                ++f.dial_live;
            }
            if (c == target) return dc;
        }
        f.exhausted = true;
        const auto it = f.dist.find(target);
        return it != f.dist.end() ? value_of(it->second) : kUnreachable;
    }

    // The unweighted field: a plain goal-rooted BFS, resumable between windows.
    int expand_bfs(Field& f, int target, int* nb, int& n) {
        while (!f.open.empty()) {
            if (budget_ <= 0) return kUnknown;
            if (++since_poll_ >= kClockPollEvery) {
                since_poll_ = 0;
                if (out_of_time()) return kUnknown;
            }
            const int c = f.open.front();
            f.open.pop_front();
            const int dc = value_of(f.dist[c]);
            ++cells_expanded_;
            --budget_;
            // NO EARLY RETURN HERE -- see the identical note in the Dial expander above. `c` has
            // already been popped; answering before it discovers its neighbours strands them, and
            // the only cell that ever reaches this point as the target is the SOURCE. The
            // discovery check at the bottom of this loop answers every other target, and it does
            // so AFTER the push, which is why it was always safe and this was never going to be.
            neighbours(c, nb, n);
            for (int k = 0; k < n; ++k) {
                const int nc = nb[k];
                if (!free_cell(nc)) continue;
                if (f.dist.find(nc) != f.dist.end()) continue;
                // UNWEIGHTED: first discovery IS the shortest, so it is settled on the spot. That
                // is the whole point of a BFS, and it is exactly what a weighted field may NOT do.
                f.dist[nc] = (dc + 1) | kSettled;
                f.open.push_back(nc);
            }
            const auto hit = f.dist.find(target);
            if (hit != f.dist.end()) return value_of(hit->second);
        }
        f.exhausted = true;
        const auto it = f.dist.find(target);
        return it != f.dist.end() ? value_of(it->second) : kUnreachable;
    }

    GridView grid_;
    std::size_t cells_;
    std::size_t max_fields_;
    bool exact_;
    long long budget_ = 0;
    std::function<long long()> clock_;
    long long deadline_at_ = -1;
    long long since_poll_ = 0;
    // THE ACTIVE BANK: the fields every decision in this window is scored against.
    std::unordered_map<int, Field> fields_;
    std::list<int> lru_;  // most-recent goal first

    // THE WARMING BANK: the NEXT price epoch's fields, built off the critical path. Nothing reads
    // it until commit_epoch() makes it the active one, atomically, at a planning boundary.
    std::unordered_map<int, Field> warm_fields_;
    std::list<int> warm_lru_;
    std::shared_ptr<const EdgePriceSnapshot> warm_price_;
    long long warm_epoch_ = 0;
    bool warming_ = false;
    long long epoch_ = 0;
    long long epochs_committed_ = 0;
    long long epochs_abandoned_ = 0;
    long long goals_switched_ = 0;

    // The IMMUTABLE price the ACTIVE bank was BUILT against, OWNED -- not pointed at. It is swapped
    // only by commit_epoch(), and the old snapshot dies only when the last field that used it does.
    // There is no way to write to it, because EdgePriceSnapshot has no method that can.
    // The price a NEW field is born with -- the latest sealed epoch -- and the price of the field
    // currently being expanded. There is deliberately no "the active price": with a per-goal swap,
    // two goals can be in different epochs, and a field's price belongs to the field.
    std::shared_ptr<const EdgePriceSnapshot> born_price_;
    long long born_epoch_ = 0;
    std::shared_ptr<const EdgePriceSnapshot> cur_price_;
    long long prewarm_budget_ = 0;
    long long fields_built_ = 0;
    long long cells_expanded_ = 0;
    const LaneField* lanes_ = nullptr;
    int lane_penalty_ = 0;
};

}  // namespace atlas

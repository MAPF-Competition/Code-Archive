#include "guidance_search.h"

#include <algorithm>
#include <queue>
#include <stdexcept>

#include "../../core/orientation.h"
#include "../../geom/action_tube.h"

namespace atlas {
namespace {

// Poll the injected clock every this many expansions. Polling every expansion costs more
// than the expansion does; polling only between robots is not a bound at all, because one
// robot's search on a 4096-cell map with an 8-slot horizon can outlive the whole window.
constexpr long long kClockPollEvery = 64;

// The four ATLAS actions, in a FIXED order. This is the successor order and it is part of
// the determinism contract: the reference shuffles here, and a shuffle is a different plan
// every run.
constexpr Act kSuccessors[4] = {Act::FW, Act::CR, Act::CCR, Act::W};

bool free_cell(int cell, const GridView& grid) {
    if (cell < 0 || cell >= grid.rows * grid.cols) return false;
    return (*grid.map)[static_cast<std::size_t>(cell)] != 1;
}

int neighbour_in(int cell, int direction, const GridView& grid) {
    const int cols = grid.cols;
    const int row = cell / cols;
    const int col = cell % cols;
    int nrow = row;
    int ncol = col;
    switch (direction) {
        case kEast: ncol = col + 1; break;
        case kSouth: nrow = row + 1; break;
        case kWest: ncol = col - 1; break;
        case kNorth: nrow = row - 1; break;
        default: return -1;
    }
    if (nrow < 0 || nrow >= grid.rows || ncol < 0 || ncol >= cols) return -1;
    const int ncell = nrow * cols + ncol;
    return free_cell(ncell, grid) ? ncell : -1;
}

}  // namespace

int forward_cell_of(int cell, int orientation, const GridView& grid) {
    return neighbour_in(cell, orientation, grid);
}

int rotation_claim_cell(int cell, int resulting_orientation, const GridView& grid) {
    return neighbour_in(cell, resulting_orientation, grid);
}

bool guidance_step_for(int action_slot, Act action, int cell, int orientation,
                       const GridView& grid, GuidanceStep& out) {
    out.action_slot = action_slot;
    out.requested_action = action;
    switch (action) {
        case Act::FW: {
            const int ahead = forward_cell_of(cell, orientation, grid);
            if (ahead < 0) return false;  // an FW into a wall is not a step; it is a bug upstream
            out.claimed_cell = ahead;
            out.resulting_cell = ahead;
            out.resulting_orientation = orientation;
            return true;
        }
        case Act::CR:
        case Act::CCR: {
            const int facing = action == Act::CR ? turn_cw(orientation) : turn_ccw(orientation);
            // The turn does not move the robot. Its CLAIM is the neighbour it turns toward --
            // and -1 when that neighbour is a wall, because no cell expresses that turn to
            // Atlas PIBT and inventing one would hand the fleet a claim on a wall.
            out.claimed_cell = rotation_claim_cell(cell, facing, grid);
            out.resulting_cell = cell;
            out.resulting_orientation = facing;
            return true;
        }
        case Act::W:
            out.claimed_cell = cell;
            out.resulting_cell = cell;
            out.resulting_orientation = orientation;
            return true;
        case Act::NA:
        default:
            return false;
    }
}

BoundaryState guidance_root(const RobotState& state, int cols) {
    const std::optional<BoundaryState> at = state.boundary_state();
    if (at.has_value()) return *at;
    if (!state.is_committed()) return BoundaryState(state.cell(), state.orientation());

    // Replay the committed action through the SAME tube physics the executor runs, one tick
    // at a time, until the counter completes. Dividing elapsed ticks by counter_max instead
    // would hand a DELAYED robot somebody else's boundary.
    TubeState tube = state.to_tube_state();
    const Act committed = state.current_action();
    const int remaining = state.counter_max() - state.counter_count();
    for (int i = 0; i < remaining && i < state.counter_max(); ++i) {
        tube = next_state(tube, committed, cols);
    }
    return BoundaryState(tube.location, tube.orientation);
}

GuidancePath terminal_hold_path(const GuidanceRequest& request, int horizon) {
    GuidancePath p;
    p.robot = request.robot;
    p.task_generation = request.task_generation;
    p.root = request.root;
    for (int t = 0; t < horizon; ++t) {
        p.steps.push_back(GuidanceStep{t, Act::W, request.root.cell(), request.root.cell(),
                                       request.root.orientation()});
    }
    return p;
}

bool prior_is_valid(const GuidancePath& prior, const GuidanceRequest& request) {
    return prior.robot == request.robot && prior.task_generation == request.task_generation &&
           prior.root.cell() == request.root.cell() &&
           prior.root.orientation() == request.root.orientation() && !prior.steps.empty();
}

GuidancePath pad_to_horizon(const GuidancePath& path, int horizon) {
    GuidancePath out = path;
    if (static_cast<int>(out.steps.size()) >= horizon) {
        out.steps.resize(static_cast<std::size_t>(horizon));
        return out;
    }
    int cell = out.steps.empty() ? out.root.cell() : out.steps.back().resulting_cell;
    int ori = out.steps.empty() ? out.root.orientation() : out.steps.back().resulting_orientation;
    for (int t = static_cast<int>(out.steps.size()); t < horizon; ++t) {
        out.steps.push_back(GuidanceStep{t, Act::W, cell, cell, ori});
    }
    return out;
}

GuidanceSearch::GuidanceSearch(GridView grid, SmallLllgProfile profile)
    : grid_(grid), profile_(profile) {
    if (grid.map == nullptr || grid.rows <= 0 || grid.cols <= 0) {
        throw std::invalid_argument("GuidanceSearch: grid is empty");
    }
    if (profile.guidance_horizon <= 0) {
        throw std::invalid_argument("GuidanceSearch: guidance_horizon must be > 0");
    }
    cells_ = grid.rows * grid.cols;
    const std::size_t states = static_cast<std::size_t>(profile.guidance_horizon + 1) *
                               static_cast<std::size_t>(cells_) * 4u;
    closed_stamp_.assign(states, 0);
}

bool GuidanceSearch::closed(int slot, int cell, int orientation) const {
    const std::size_t idx =
        (static_cast<std::size_t>(slot) * static_cast<std::size_t>(cells_) +
         static_cast<std::size_t>(cell)) * 4u + static_cast<std::size_t>(orientation);
    return closed_stamp_[idx] == stamp_;
}

void GuidanceSearch::close(int slot, int cell, int orientation) {
    const std::size_t idx =
        (static_cast<std::size_t>(slot) * static_cast<std::size_t>(cells_) +
         static_cast<std::size_t>(cell)) * 4u + static_cast<std::size_t>(orientation);
    closed_stamp_[idx] = stamp_;
}

GuidancePath GuidanceSearch::keep(const GuidanceRequest& request, const GuidancePath* prior,
                                  GuidanceSearchStats& stats) const {
    if (prior != nullptr && prior_is_valid(*prior, request)) {
        stats.outcome = GuidanceOutcome::kSeedKept;
        return pad_to_horizon(*prior, profile_.guidance_horizon);
    }
    stats.outcome = GuidanceOutcome::kTerminalHold;
    return terminal_hold_path(request, profile_.guidance_horizon);
}

GuidancePath GuidanceSearch::reconstruct(int node_id, const GuidanceRequest& request) const {
    std::vector<int> chain;
    for (int at = node_id; at >= 0; at = arena_[static_cast<std::size_t>(at)].parent) {
        chain.push_back(at);
    }
    std::reverse(chain.begin(), chain.end());

    GuidancePath p;
    p.robot = request.robot;
    p.task_generation = request.task_generation;
    p.root = request.root;
    for (std::size_t k = 1; k < chain.size(); ++k) {
        const Node& parent = arena_[static_cast<std::size_t>(chain[k - 1])];
        const Node& node = arena_[static_cast<std::size_t>(chain[k])];
        GuidanceStep step;
        // The mapping cannot fail here: every node in the chain was produced BY this mapping.
        guidance_step_for(parent.slot, node.action, parent.cell, parent.orientation, grid_, step);
        p.steps.push_back(step);
    }
    // A robot that reaches its errand inside the horizon HOLDS it for the rest. The reference
    // fills the remaining window with the goal vertex for exactly this reason: a path that
    // simply stops is read by the reservation table as a robot that vanishes.
    return pad_to_horizon(p, profile_.guidance_horizon);
}

GuidancePath GuidanceSearch::plan(const GuidanceRequest& request, GoalDistance& dist,
                                  const SoftReservationTable& table, const Deadline& deadline,
                                  const GuidancePath* prior, GuidanceSearchStats& stats) {
    const int horizon = profile_.guidance_horizon;
    const int root_cell = request.root.cell();
    const int root_ori = request.root.orientation();

    if (!free_cell(root_cell, grid_) || !is_orientation(root_ori)) {
        return keep(request, prior, stats);
    }
    // An idle robot has no errand to descend toward, and an ARRIVED one has already
    // descended. Both HOLD -- and holding is the correct guidance, not a failure: it is what
    // reserves the cell they are standing in against the fleet that has to route around them.
    if (request.goal_cell < 0 || request.goal_cell == root_cell) {
        stats.outcome = GuidanceOutcome::kTerminalHold;
        return terminal_hold_path(request, horizon);
    }
    if (!deadline.may_start(Tier::Improve) || deadline.expired()) {
        stats.deadline_cut = true;
        return keep(request, prior, stats);
    }

    const auto heuristic = [&](int cell) { return dist.distance(request.goal_cell, cell); };
    const int root_h = heuristic(root_cell);
    if (root_h == GoalDistance::kUnknown || root_h >= GoalDistance::kUnreachable) {
        // The oracle cannot answer -- a large map, or the window's expansion budget is gone.
        // Ranking a whole search against a bound it did not produce is how a half-built
        // answer becomes a plan. Refuse, keep what we had.
        stats.distance_unavailable = true;
        return keep(request, prior, stats);
    }

    ++stamp_;
    arena_.clear();

    const auto worse = [this](int a, int b) {
        const Node& x = arena_[static_cast<std::size_t>(a)];
        const Node& y = arena_[static_cast<std::size_t>(b)];
        if (x.f != y.f) return x.f > y.f;
        if (x.multiplicity != y.multiplicity) return x.multiplicity > y.multiplicity;
        if (x.rotations != y.rotations) return x.rotations > y.rotations;
        if (x.waits != y.waits) return x.waits > y.waits;
        if (x.key != y.key) return x.key > y.key;
        return x.id > y.id;  // the arena index: a TOTAL order, so no tie survives to a coin flip
    };
    std::priority_queue<int, std::vector<int>, decltype(worse)> open(worse);

    Node root;
    root.id = 0;
    root.cell = root_cell;
    root.orientation = root_ori;
    root.f = static_cast<long long>(root_h);
    root.key = (to_int(Act::W) * cells_ + root_cell) * 4 + root_ori;
    arena_.push_back(root);
    open.push(0);

    long long since_poll = 0;
    while (!open.empty()) {
        const int top = open.top();
        open.pop();
        const Node node = arena_[static_cast<std::size_t>(top)];
        if (closed(node.slot, node.cell, node.orientation)) continue;
        close(node.slot, node.cell, node.orientation);

        if (node.cell == request.goal_cell || node.slot >= horizon) {
            stats.outcome = GuidanceOutcome::kPlanned;
            return reconstruct(node.id, request);
        }

        ++stats.expansions;
        if (stats.expansions > profile_.max_guidance_expansions) {
            stats.node_cap_cut = true;
            return keep(request, prior, stats);
        }
        if (++since_poll >= kClockPollEvery) {
            since_poll = 0;
            if (!deadline.may_start(Tier::Improve) || deadline.expired()) {
                stats.deadline_cut = true;
                return keep(request, prior, stats);
            }
        }

        for (const Act action : kSuccessors) {
            GuidanceStep step;
            if (!guidance_step_for(node.slot, action, node.cell, node.orientation, grid_, step)) {
                continue;
            }
            const int next_slot = node.slot + 1;
            if (closed(next_slot, step.resulting_cell, step.resulting_orientation)) continue;

            const int h = heuristic(step.resulting_cell);
            if (h == GoalDistance::kUnknown) {
                stats.distance_unavailable = true;
                return keep(request, prior, stats);
            }
            if (h >= GoalDistance::kUnreachable) continue;  // that cell reaches nothing

            // The PRICE of this transition: everyone already standing where we are going,
            // everyone coming the other way down the same edge, and everyone PARKED there.
            const int hit = table.collisions(node.slot, node.cell, step.resulting_cell) +
                            table.terminal_collisions(node.slot, step.resulting_cell);

            Node child = node;
            child.id = static_cast<int>(arena_.size());
            child.parent = node.id;
            child.cell = step.resulting_cell;
            child.orientation = step.resulting_orientation;
            child.slot = next_slot;
            child.collide_slots += (hit >= 1) ? 1 : 0;
            child.multiplicity += hit;
            child.rotations += (action == Act::CR || action == Act::CCR) ? 1 : 0;
            child.waits += (action == Act::W) ? 1 : 0;
            child.action = action;
            child.key = (to_int(action) * cells_ + child.cell) * 4 + child.orientation;
            // Section 5.4, key 1. `slot` IS the elapsed cost: every ATLAS action -- forward,
            // rotation, wait -- consumes exactly one action slot, so a rotation is not free
            // here the way it is in a cell-only guidance.
            child.f = static_cast<long long>(child.slot) + static_cast<long long>(h) +
                      static_cast<long long>(profile_.collision_penalty) *
                          static_cast<long long>(child.collide_slots);
            arena_.push_back(child);
            open.push(child.id);
        }
    }

    // W is always available, so the frontier can always reach the horizon and this is
    // unreachable in practice. It is still a HOLD and not a partial path: an exhausted
    // frontier has no path to hand back, and inventing one is the failure this file exists
    // to prevent.
    return keep(request, prior, stats);
}

}  // namespace atlas

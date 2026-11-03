#include "lacam_search.h"

#include <algorithm>
#include <utility>

namespace atlas {
namespace {

void require(bool ok, const char* what) {
    if (!ok) throw std::invalid_argument(what);
}

template <typename T>
const T& at_or_throw(const std::deque<T>& d, int id, const char* what) {
    if (id < 0 || static_cast<std::size_t>(id) >= d.size()) throw std::out_of_range(what);
    return d[static_cast<std::size_t>(id)];
}

}  // namespace

// ---------------------------------------------------------------------- arenas ----

ConfigurationId ConfigurationArena::add(std::vector<RobotState> states, std::vector<char> arrived,
                                        std::uint64_t task_generation) {
    LllgConfiguration c;
    c.digest = configuration_digest(states, arrived, task_generation);
    c.states = std::move(states);
    c.arrived = std::move(arrived);
    c.task_generation = task_generation;
    nodes_.push_back(std::move(c));
    return static_cast<ConfigurationId>(nodes_.size()) - 1;
}

const LllgConfiguration& ConfigurationArena::get(ConfigurationId id) const {
    return at_or_throw(nodes_, id, "ConfigurationArena: unknown id");
}

long long ConfigurationArena::bytes() const {
    long long b = 0;
    for (const LllgConfiguration& c : nodes_) {
        b += static_cast<long long>(sizeof(LllgConfiguration));
        b += static_cast<long long>(c.states.size() * sizeof(RobotState));
        b += static_cast<long long>(c.arrived.size());
    }
    return b;
}

GuidanceId GuidanceArena::add(std::vector<GuidancePath> paths) {
    nodes_.push_back(std::move(paths));
    return static_cast<GuidanceId>(nodes_.size()) - 1;
}

const std::vector<GuidancePath>& GuidanceArena::get(GuidanceId id) const {
    return at_or_throw(nodes_, id, "GuidanceArena: unknown id");
}

long long GuidanceArena::bytes() const {
    long long b = 0;
    for (const std::vector<GuidancePath>& paths : nodes_) {
        for (const GuidancePath& p : paths) {
            b += static_cast<long long>(sizeof(GuidancePath));
            b += static_cast<long long>(p.steps.size() * sizeof(GuidanceStep));
        }
    }
    return b;
}

TransitionId TransitionArena::add(Transition t) {
    t.id = static_cast<TransitionId>(nodes_.size());
    nodes_.push_back(std::move(t));
    return static_cast<TransitionId>(nodes_.size()) - 1;
}

const Transition& TransitionArena::get(TransitionId id) const {
    return at_or_throw(nodes_, id, "TransitionArena: unknown id");
}

long long TransitionArena::bytes() const {
    long long b = 0;
    for (const Transition& t : nodes_) {
        b += static_cast<long long>(sizeof(Transition));
        b += static_cast<long long>(t.actions.size() * sizeof(Act));
    }
    return b;
}

HighLevelNodeId HighLevelArena::add(HighLevelNode n) {
    n.id = static_cast<HighLevelNodeId>(nodes_.size());
    nodes_.push_back(n);
    return n.id;
}

const HighLevelNode& HighLevelArena::get(HighLevelNodeId id) const {
    return at_or_throw(nodes_, id, "HighLevelArena: unknown id");
}

long long HighLevelArena::bytes() const {
    return static_cast<long long>(nodes_.size() * sizeof(HighLevelNode));
}

// THE PRE-REGISTERED FALLBACK ORDER (plan 6.2). Fixed before any score was observed, and every
// term is an integer: no float, no address, no clock, no insertion order can decide a plan.
bool ranks_before(const HighLevelNode& a, const HighLevelNode& b) {
    if (a.depth != b.depth) return a.depth > b.depth;
    if (a.arrived_count != b.arrived_count) return a.arrived_count > b.arrived_count;
    if (a.goal_sum != b.goal_sum) return a.goal_sum < b.goal_sum;
    if (a.waits != b.waits) return a.waits < b.waits;
    if (a.rotations != b.rotations) return a.rotations < b.rotations;
    return a.digest < b.digest;
}

// ----------------------------------------------------------------------- search ----

LacamSearch::LacamSearch(GridView grid, AgentSize agent_size, SmallLllgProfile profile,
                         PibtCaps caps)
    : grid_(grid),
      profile_(profile),
      caps_(caps),
      cells_(grid.rows * grid.cols),
      generator_(grid, agent_size, caps, profile.motion_only_guidance),
      bank_(grid, profile) {}

// The exact distance sum, with a FINITE stand-in for the cells the oracle cannot price. A
// robot whose errand is unreachable contributes the same constant at every node, so it cannot
// tilt the order -- and it cannot poison the sum into an overflow either.
long long LacamSearch::goal_sum_(const std::vector<RobotState>& states,
                                 const std::vector<int>& goal_cell, GoalDistance& dist) const {
    long long sum = 0;
    for (std::size_t i = 0; i < states.size(); ++i) {
        const int g = goal_cell[i];
        if (g < 0) continue;
        const int d = dist.distance(g, states[i].cell());
        sum += (d >= GoalDistance::kUnreachable) ? static_cast<long long>(cells_)
                                                 : static_cast<long long>(d);
    }
    return sum;
}

GuidanceId LacamSearch::build_guidance_(const std::vector<RobotState>& states,
                                        const LllgSearchInput& in,
                                        const std::vector<GuidancePath>* parent, GoalDistance& dist,
                                        const Deadline& deadline, LllgTelemetry& out) {
    const std::size_t n = states.size();
    LocalGuidanceInput gi;
    gi.roots.reserve(n);
    for (const RobotState& s : states) gi.roots.push_back(guidance_root(s, grid_.cols));
    gi.goal_cell = in.goal_cell;
    gi.order = in.priority_order;
    gi.task_generation = task_generation_digest(in.goal_cell);

    if (parent == nullptr) {
        // ONLY the root seeds from the previously accepted plan (plan 6.2 step 5).
        gi.seeds = in.root_seeds;
    } else {
        for (std::size_t i = 0; i < n; ++i) {
            const GuidancePath& p = (*parent)[i];
            if (p.steps.size() < 2) continue;
            GuidanceSeed seed;
            seed.robot = static_cast<int>(i);
            seed.goal_cell = in.goal_cell[i];
            // The boundary the parent's guidance PREDICTED after its first slot. When PIBT
            // overrode that guidance the child's real root differs, the bank refuses the seed
            // whole as a state deviation, and the ledger says so. A seed rooted at the child's
            // ACTUAL state would make that check vacuous -- and a vacuous check is how a warm
            // start keeps reporting reuse long after it stopped reusing anything.
            seed.root =
                BoundaryState(p.steps[0].resulting_cell, p.steps[0].resulting_orientation);
            seed.actions.reserve(p.steps.size() - 1);
            for (std::size_t k = 1; k < p.steps.size(); ++k) {
                seed.actions.push_back(p.steps[k].requested_action);
            }
            gi.seeds.push_back(std::move(seed));
        }
    }

    LocalGuidanceResult r = bank_.build(gi, dist, deadline);
    r.stats.merge_into(out);
    return guidance_.add(std::move(r.paths));
}

bool LacamSearch::expand_(HighLevelNodeId h, const LllgSearchInput& in, GoalDistance& dist,
                          const Deadline& deadline, LllgSearchResult& res) {
    const HighLevelNode parent = high_level_.get(h);  // a COPY: the arena grows below
    const LllgConfiguration& cfg = configs_.get(parent.config);  // a deque ref: it does not
    const int n = static_cast<int>(cfg.states.size());

    const ConstraintNodeId low = frontier_[static_cast<std::size_t>(h)].front();
    frontier_[static_cast<std::size_t>(h)].pop_front();
    ++res.telemetry.low_level_constraints_expanded;

    std::vector<int> forced = constraints_.forced_cells(low, n);
    bool constrained = false;
    for (const int c : forced) {
        if (c >= 0) constrained = true;
    }
    if (!constrained) forced.clear();  // the ROOT constraint: causalPIBT decides everybody

    SuccessorTelemetry stel;
    const Successor s =
        generator_.generate(cfg.states, cfg.arrived, in.goal_cell, in.priority_order,
                            guidance_.get(parent.guidance), forced, dist, deadline,
                            /*step_id=*/parent.depth, stel);
    stel.merge_into(res.telemetry);
    ++res.telemetry.high_level_nodes_expanded;

    if (!s.produced) {
        // An impossible constraint node is DROPPED (counted in the telemetry above); a cut step
        // is not a joint decision at all. Neither is ever relaxed into a fleet vector.
        if (s.refusal == SuccessorRefusal::kDeadline) res.cuts.deadline = true;
        return false;
    }

    append_siblings_(h, low, s, cfg, in, res);

    const std::uint64_t key = configuration_digest(s.child, s.arrived, cfg.task_generation);
    if (explored_.find(key) != explored_.end()) {
        ++res.telemetry.duplicate_configurations;
        return false;
    }
    if (static_cast<long long>(high_level_.size()) >= profile_.max_high_level_nodes) {
        res.cuts.high_level_node_cap = true;
        return false;
    }
    return append_child_(h, parent, cfg, low, s, key, in, dist, deadline, res);
}

void LacamSearch::append_siblings_(HighLevelNodeId h, ConstraintNodeId low, const Successor& s,
                                   const LllgConfiguration& cfg, const LllgSearchInput& in,
                                   LllgSearchResult& res) {
    const int n = static_cast<int>(cfg.states.size());
    const int d = constraints_.get(low).depth;
    if (d >= n) return;  // every robot in this node's chain is already pinned

    if (static_cast<long long>(constraints_.size()) >= profile_.max_constraint_nodes) {
        res.cuts.constraint_node_cap = true;
        return;
    }
    // One robot per level -- the d-th of the search's deterministic order -- and one child per
    // candidate the WITNESS ranked, in that ranked order. Pushing them onto the BACK of a FIFO
    // frontier is what makes the best-ranked alternative the next one tried.
    const int robot = in.priority_order[static_cast<std::size_t>(d)];
    const std::vector<ConstraintNodeId> kids =
        constraints_.expand(low, robot, s.witness.candidates[static_cast<std::size_t>(robot)],
                            grid_, cfg.states);
    for (const ConstraintNodeId k : kids) {
        frontier_[static_cast<std::size_t>(h)].push_back(k);
    }
}

bool LacamSearch::append_child_(HighLevelNodeId h, const HighLevelNode& parent,
                                const LllgConfiguration& cfg, ConstraintNodeId low,
                                const Successor& s, std::uint64_t key, const LllgSearchInput& in,
                                GoalDistance& dist, const Deadline& deadline,
                                LllgSearchResult& res) {
    Transition t;
    t.from = parent.config;
    t.constraint = low;
    t.actions = s.actions;
    t.receipt = s.receipt;
    t.waits = s.waits;
    t.rotations = s.rotations;

    HighLevelNode child;
    child.parent = h;
    child.config = configs_.add(s.child, s.arrived, cfg.task_generation);
    child.depth = parent.depth + 1;
    child.arrived_count = s.arrived_count;
    child.goal_sum = goal_sum_(s.child, in.goal_cell, dist);
    child.waits = parent.waits + s.waits;
    child.rotations = parent.rotations + s.rotations;
    child.digest = key;
    t.to = child.config;
    child.incoming = transitions_.add(std::move(t));
    child.guidance = build_guidance_(configs_.get(child.config).states, in,
                                     &guidance_.get(parent.guidance), dist, deadline,
                                     res.telemetry);

    const HighLevelNodeId id = high_level_.add(child);
    frontier_.emplace_back();
    frontier_.back().push_back(constraints_.root());
    explored_.emplace(key, id);
    open_.push_front(id);  // LIFO: the reference's push_front, and the reason this is depth-first

    return child.depth >= profile_.search_horizon;
}

void LacamSearch::reconstruct_(HighLevelNodeId selected, int fleet, LllgSearchResult& res) const {
    const HighLevelNode& best = high_level_.get(selected);
    res.selected = selected;
    res.depth = best.depth;
    res.predicted = configs_.get(best.config).states;
    res.arrived = configs_.get(best.config).arrived;
    res.actions.assign(static_cast<std::size_t>(fleet), std::vector<Act>{});
    res.receipts.assign(static_cast<std::size_t>(best.depth), CertificateReceipt{});

    // Walk the parent chain and fill each slot from the BACK. Every edge on the chain is a
    // certified joint decision -- the search cannot append a node from anything else -- so the
    // reconstructed row is complete for every robot, at every slot, by construction.
    HighLevelNodeId cur = selected;
    for (int slot = best.depth - 1; slot >= 0; --slot) {
        const HighLevelNode& node = high_level_.get(cur);
        const Transition& t = transitions_.get(node.incoming);
        res.receipts[static_cast<std::size_t>(slot)] = t.receipt;
        for (int r = 0; r < fleet; ++r) {
            res.actions[static_cast<std::size_t>(r)].push_back(
                t.actions[static_cast<std::size_t>(r)]);
        }
        cur = node.parent;
    }
    for (std::vector<Act>& row : res.actions) {
        std::reverse(row.begin(), row.end());  // filled back-to-front along the parent chain
    }
}

long long LacamSearch::arena_bytes_() const {
    return configs_.bytes() + guidance_.bytes() + transitions_.bytes() + high_level_.bytes() +
           static_cast<long long>(constraints_.size() * sizeof(ConstraintNode));
}

void LacamSearch::reset_() {
    configs_ = ConfigurationArena{};
    guidance_ = GuidanceArena{};
    transitions_ = TransitionArena{};
    high_level_ = HighLevelArena{};
    constraints_ = ConstraintArena{};
    open_.clear();
    frontier_.clear();
    explored_.clear();
}

HighLevelNodeId LacamSearch::seed_root_(const LllgSearchInput& in, GoalDistance& dist,
                                        const Deadline& deadline, LllgSearchResult& res) {
    const std::size_t n = in.states.size();
    std::vector<char> arrived(n, 0);
    int arrived_count = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (in.goal_cell[i] >= 0 && in.states[i].cell() == in.goal_cell[i]) {
            arrived[i] = 1;
            ++arrived_count;
        }
    }

    HighLevelNode root;
    root.parent = kNoHighLevelNode;
    root.incoming = kNoTransition;
    root.config = configs_.add(in.states, arrived, task_generation_digest(in.goal_cell));
    root.depth = 0;
    root.arrived_count = arrived_count;
    root.goal_sum = goal_sum_(in.states, in.goal_cell, dist);
    root.digest = configs_.get(root.config).digest;
    // ONLY the root seeds from the previously accepted plan (plan 6.2 step 5).
    root.guidance = build_guidance_(in.states, in, /*parent=*/nullptr, dist, deadline,
                                    res.telemetry);

    const HighLevelNodeId id = high_level_.add(root);
    frontier_.emplace_back();
    frontier_.back().push_back(constraints_.root());
    explored_.emplace(root.digest, id);
    open_.push_front(id);
    return id;
}

HighLevelNodeId LacamSearch::select_(const LllgSearchResult& res, HighLevelNodeId root) const {
    // Every node in the arena is a COMPLETE certified prefix -- the search cannot append one from
    // a refused successor -- so this is a choice among PLANS and never a truncation of one.
    if (res.horizon_reached) return open_.front();
    HighLevelNodeId best = root;
    for (std::size_t i = 1; i < high_level_.size(); ++i) {
        const HighLevelNodeId id = static_cast<HighLevelNodeId>(i);
        if (ranks_before(high_level_.get(id), high_level_.get(best))) best = id;
    }
    return best;
}

void LacamSearch::finalize_telemetry_(int fleet, LllgSearchResult& res) const {
    res.telemetry.high_level_nodes_created = static_cast<long long>(high_level_.size());
    res.telemetry.low_level_constraints_created = constraints_.telemetry().created;
    res.telemetry.low_level_constraints_rejected += constraints_.telemetry().rejected;
    res.telemetry.successors_selected = res.depth;
    res.telemetry.selected_slots =
        static_cast<long long>(res.depth) * static_cast<long long>(fleet);
    res.telemetry.peak_arena_bytes = arena_bytes_();

    // A plan is a SELECTION whatever bound produced it; a depth-0 result is not a silent empty
    // plan, it NAMES the bound that left it empty.
    if (res.depth > 0) {
        res.outcome = LllgOutcome::kSelected;
    } else if (res.cuts.deadline) {
        res.outcome = LllgOutcome::kDeadline;
    } else {
        res.outcome = LllgOutcome::kNoCompletePath;
    }
    res.telemetry.record(res.outcome);
}

LllgSearchResult LacamSearch::run(const LllgSearchInput& in, GoalDistance& dist,
                                  const Deadline& deadline) {
    const std::size_t n = in.states.size();
    require(n > 0, "LacamSearch: an empty fleet is not a configuration");
    require(in.goal_cell.size() == n, "LacamSearch: goal_cell does not cover the fleet");
    require(in.priority_order.size() == n, "LacamSearch: priority_order does not cover the fleet");

    reset_();
    LllgSearchResult res;
    const HighLevelNodeId root_id = seed_root_(in, dist, deadline, res);

    // ---- the lazy high-level loop (plan 6.2, steps 3-10) ----
    while (true) {
        // Tier::Improve and nothing above it: LLLG may never consume the publication margin.
        if (!deadline.may_start(Tier::Improve)) {
            res.cuts.deadline = true;
            ++res.telemetry.deadline_cuts[static_cast<std::size_t>(LllgStage::kHighLevel)];
            break;
        }
        if (open_.empty()) {
            res.cuts.open_exhausted = true;
            break;
        }
        const HighLevelNodeId h = open_.front();
        if (frontier_[static_cast<std::size_t>(h)].empty()) {
            open_.pop_front();  // this node's constraint tree is exhausted; it can offer nothing
            continue;
        }
        if (expand_(h, in, dist, deadline, res)) {
            res.horizon_reached = true;
            break;
        }
        if (res.cuts.deadline || res.cuts.high_level_node_cap) break;
    }

    reconstruct_(select_(res, root_id), static_cast<int>(n), res);
    finalize_telemetry_(static_cast<int>(n), res);
    return res;
}

}  // namespace atlas

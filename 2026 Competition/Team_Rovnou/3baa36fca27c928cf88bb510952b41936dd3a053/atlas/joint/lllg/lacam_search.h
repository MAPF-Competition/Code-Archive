#pragma once
// THE BOUNDED WINDOWED LaCAM SEARCH (plan section 6). Serial, integer-keyed, append-only.
// Framework-FREE: stdlib + atlas headers only.
//
// WHAT IT IS. A high-level search over CONFIGURATIONS -- (cell, orientation) for every robot
// plus the arrival bits -- whose successors are produced by the ONE Atlas causalPIBT under a
// low-level tree of forced claims. Depth is counted in COMPLETE ATLAS ACTION SLOTS, not
// simulator ticks: an FW/CR/CCR is advanced to its nominal action boundary before it becomes
// a node, because that is the only state the executor is ever free to be re-planned from.
//
// WHAT IT IS NOT, AND THIS IS LOAD-BEARING. It is not an anytime optimizer. There is no
// LaCAM*, no LNS, no PLNS, no Monte-Carlo trial: the search stops at the FIRST configuration
// that reaches the horizon, and a cut returns the deepest COMPLETE certified prefix it already
// holds, under a partial order fixed in the plan BEFORE any score was observed. Ranking
// candidates by a private score this repo has not calibrated is precisely the selection-ceiling
// experiment that has now been refuted four times; changing this order is a separate,
// pre-registered objective experiment and not an implementation detail.
//
// WHY A PARTIAL FLEET VECTOR CAN NEVER LEAVE HERE. The deadline can cut a PIBT step halfway
// through the priority order, and the robots it never reached hold -- so the vector LOOKS
// complete and nobody planned it. Such a step yields NO successor (successor_generator.h), so
// no node is ever appended from one, so every node in the arena is a fully certified joint
// decision and every prefix reconstructed from one is complete for every robot. That is why
// the deadline path here is a SELECTION among nodes and never a truncation of a vector.
//
// WHY THE NODES ARE IMMUTABLE VALUES IN ARENAS. Raw owning pointers into a search that grows
// while a caller holds them is how this planner shipped a use-after-free across a thread
// boundary. Nodes are values in append-only std::deques addressed by integer id; a reference
// handed out survives every later append; nothing published points into scratch. The two
// containers that DO change -- OPEN, and each node's low-level frontier -- are ephemeral
// indices owned by the search, and they never expose mutable node state.
//
// WHY EXPLORED IS KEYED ON THE CONFIGURATION DIGEST AND NOTHING ELSE. Constraint content is
// not an identity: the same forced claims under a different configuration are a different
// successor. And the key must be exactly as fine as the physics -- cells alone would collapse
// a fleet facing four different ways into one node, and in an oriented model those have
// different children. See lllg/config_key.h.
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <stdexcept>
#include <vector>

#include "../../core/action.h"
#include "../../core/agent_size.h"
#include "../../core/robot_state.h"
#include "../../geom/box_motion.h"
#include "../../runtime/deadline.h"
#include "../goal_distance.h"
#include "../pibt.h"
#include "config_key.h"
#include "constraint_tree.h"
#include "local_guidance.h"
#include "successor_generator.h"
#include "telemetry.h"
#include "types.h"

namespace atlas {

using ConfigurationId = int;
using GuidanceId = int;
using TransitionId = int;
using HighLevelNodeId = int;

inline constexpr ConfigurationId kNoConfiguration = -1;
inline constexpr GuidanceId kNoGuidance = -1;
inline constexpr TransitionId kNoTransition = -1;
inline constexpr HighLevelNodeId kNoHighLevelNode = -1;

// ---------------------------------------------------------------------- arenas ----
//
// One shape, four payloads. A std::deque and not a std::vector: the search holds references
// across appends, and a vector would reallocate them into undefined behaviour.

class ConfigurationArena {
public:
    // Computes and stores the digest -- the EXPLORED key -- so no caller can store a
    // configuration under a key it computed differently.
    ConfigurationId add(std::vector<RobotState> states, std::vector<char> arrived,
                        std::uint64_t task_generation);
    const LllgConfiguration& get(ConfigurationId id) const;  // THROWS std::out_of_range
    std::size_t size() const { return nodes_.size(); }
    long long bytes() const;

private:
    std::deque<LllgConfiguration> nodes_;
};

class GuidanceArena {
public:
    GuidanceId add(std::vector<GuidancePath> paths);
    const std::vector<GuidancePath>& get(GuidanceId id) const;  // THROWS std::out_of_range
    std::size_t size() const { return nodes_.size(); }
    long long bytes() const;

private:
    std::deque<std::vector<GuidancePath>> nodes_;
};

// ONE search edge. It carries its certificate receipt because an edge whose safety cannot be
// named after the fact is an edge nobody can audit -- and "a candidate bypassed certification"
// is an immediate STOP that a receipt is the only way to detect.
struct Transition {
    TransitionId id = kNoTransition;
    ConfigurationId from = kNoConfiguration;
    ConfigurationId to = kNoConfiguration;
    ConstraintNodeId constraint = kNoConstraintNode;  // the low-level node that produced it
    std::vector<Act> actions;                         // certified, one per robot
    CertificateReceipt receipt;
    int waits = 0;
    int rotations = 0;
};

class TransitionArena {
public:
    TransitionId add(Transition t);
    const Transition& get(TransitionId id) const;  // THROWS std::out_of_range
    std::size_t size() const { return nodes_.size(); }
    long long bytes() const;

private:
    std::deque<Transition> nodes_;
};

// IMMUTABLE. Everything a fallback selection needs is computed once, at construction, from the
// parent and the edge -- so selecting under a cut costs no distance queries, spends none of the
// planner's expansion budget, and cannot depend on when the clock happened to stop.
struct HighLevelNode {
    HighLevelNodeId id = kNoHighLevelNode;
    HighLevelNodeId parent = kNoHighLevelNode;
    TransitionId incoming = kNoTransition;
    ConfigurationId config = kNoConfiguration;
    GuidanceId guidance = kNoGuidance;

    int depth = 0;          // [action_slots] from the root
    int arrived_count = 0;  // robots that have visited their CURRENT errand in this search
    long long goal_sum = 0; // [cells] sum of exact GoalDistance over the fleet
    long long waits = 0;    // [action_slots] cumulative, root-to-node
    long long rotations = 0;
    std::uint64_t digest = 0;  // the configuration digest: the EXPLORED key
};

class HighLevelArena {
public:
    HighLevelNodeId add(HighLevelNode n);          // stamps and returns the id
    const HighLevelNode& get(HighLevelNodeId id) const;  // THROWS std::out_of_range
    std::size_t size() const { return nodes_.size(); }
    long long bytes() const;

private:
    std::deque<HighLevelNode> nodes_;
};

// THE PRE-REGISTERED FALLBACK ORDER (plan 6.2), as a predicate: greater depth; more robots that
// visited their current errand; smaller exact goal-distance sum; fewer certified waits; fewer
// rotations; then the configuration digest, which is stable and total so no tie is ever broken
// by an address, an insertion order, or a clock.
bool ranks_before(const HighLevelNode& a, const HighLevelNode& b);

// ----------------------------------------------------------------------- search ----

struct LllgSearchInput {
    std::vector<RobotState> states;    // the immutable planning snapshot, per robot
    std::vector<int> goal_cell;        // the CURRENT errand (-1 == none: a value, not a hole)
    std::vector<int> priority_order;   // a permutation; ALSO the constraint tree's robot order
    // The warm start, from lllg/warm_start.h. ONLY the root seeds from the previous accepted
    // plan: every other node seeds from its PARENT's guidance, which is the reference's shape
    // and the only one whose slots line up with the node's own depth.
    std::vector<GuidanceSeed> root_seeds;
};

// Which bound stopped the search. More than one may be true; each is attributed, because "the
// search was cut" is not a finding and "the search was cut by the constraint arena cap" is.
struct LllgSearchCuts {
    bool deadline = false;
    bool high_level_node_cap = false;
    bool constraint_node_cap = false;
    bool open_exhausted = false;  // not a cut: the search genuinely ran out of configurations
};

struct LllgSearchResult {
    LllgOutcome outcome = LllgOutcome::kNoCompletePath;
    bool horizon_reached = false;

    HighLevelNodeId selected = kNoHighLevelNode;
    int depth = 0;  // [action_slots]

    // actions[robot] has EXACTLY `depth` entries -- for every robot, always. A shorter row for
    // any robot would be a partial fleet vector, which this search structurally cannot produce.
    std::vector<std::vector<Act>> actions;
    // ONE per reconstructed EDGE; receipts.size() == depth, always.
    std::vector<CertificateReceipt> receipts;

    std::vector<RobotState> predicted;  // the SELECTED configuration (the root, when depth == 0)
    std::vector<char> arrived;

    LllgSearchCuts cuts;
    LllgTelemetry telemetry;
};

class LacamSearch {
public:
    LacamSearch(GridView grid, AgentSize agent_size, SmallLllgProfile profile, PibtCaps caps);

    // The GoalDistance expansion budget belongs to the CALLER: this never calls begin_window,
    // because spending the planner's budget from inside an optional improvement is how a
    // mechanism starves the fleet it was built to help, and this repo has the receipt for it.
    //
    // THROWS std::invalid_argument on a ragged input. That is a caller bug, not an outcome.
    LllgSearchResult run(const LllgSearchInput& input, GoalDistance& dist,
                         const Deadline& deadline);

    // Read-only, valid until the next run(). For telemetry and for tests that must assert on the
    // SHAPE of the search and not merely on its answer.
    const HighLevelArena& high_level() const { return high_level_; }
    const ConfigurationArena& configurations() const { return configs_; }
    const TransitionArena& transitions() const { return transitions_; }
    const GuidanceArena& guidance() const { return guidance_; }
    const ConstraintArena& constraints() const { return constraints_; }

private:
    // Guidance for ONE configuration, warm-started from `parent_paths` (null at the root, where
    // `root_seeds` is used instead). Built at NODE CREATION, so the node's guidance id is
    // immutable like the rest of it.
    GuidanceId build_guidance_(const std::vector<RobotState>& states,
                               const LllgSearchInput& input,
                               const std::vector<GuidancePath>* parent_paths, GoalDistance& dist,
                               const Deadline& deadline, LllgTelemetry& out);

    long long goal_sum_(const std::vector<RobotState>& states, const std::vector<int>& goal_cell,
                        GoalDistance& dist) const;

    void reset_();
    HighLevelNodeId seed_root_(const LllgSearchInput& input, GoalDistance& dist,
                               const Deadline& deadline, LllgSearchResult& res);

    // Pop ONE pending low-level constraint of `h`, generate ONE certified successor under it,
    // append the lazy siblings the witness offers, and append the child node if its
    // configuration is new. Returns true when that child reached the search horizon.
    bool expand_(HighLevelNodeId h, const LllgSearchInput& input, GoalDistance& dist,
                 const Deadline& deadline, LllgSearchResult& res);

    // The lazy siblings of `low`, read from the witness (plan 6.3) -- the ONLY source, so the
    // tree never grows a second copy of the ranking rule.
    void append_siblings_(HighLevelNodeId h, ConstraintNodeId low, const Successor& s,
                          const LllgConfiguration& cfg, const LllgSearchInput& input,
                          LllgSearchResult& res);

    // Append the child node, its configuration, its transition and its guidance. Returns true
    // when the child reached the search horizon.
    bool append_child_(HighLevelNodeId h, const HighLevelNode& parent, const LllgConfiguration& cfg,
                       ConstraintNodeId low, const Successor& s, std::uint64_t key,
                       const LllgSearchInput& input, GoalDistance& dist, const Deadline& deadline,
                       LllgSearchResult& res);

    // Under the horizon, the node that reached it. Under a cut, the pre-registered partial order
    // of plan 6.2 over the COMPLETE certified prefixes the arena already holds.
    HighLevelNodeId select_(const LllgSearchResult& res, HighLevelNodeId root) const;

    void reconstruct_(HighLevelNodeId selected, int fleet, LllgSearchResult& res) const;

    // The arena totals, folded in once at the end. They are read from the arenas rather than
    // incremented as the search runs, so a counter cannot drift from the thing it counts.
    void finalize_telemetry_(int fleet, LllgSearchResult& res) const;
    long long arena_bytes_() const;

    GridView grid_;
    SmallLllgProfile profile_;
    PibtCaps caps_;
    int cells_ = 0;

    ConfigurationArena configs_;
    GuidanceArena guidance_;
    TransitionArena transitions_;
    HighLevelArena high_level_;
    ConstraintArena constraints_;

    SuccessorGenerator generator_;
    LocalGuidanceBank bank_;

    // THE EPHEMERAL INDICES. They change during a run; the NODES never do. OPEN is LIFO (the
    // reference's push_front/pop_front), and a high-level node stays at its head until its own
    // low-level frontier is exhausted -- that is what makes the constraint tree lazy rather
    // than a Cartesian product. `frontier_` is parallel to the node ids and is a member, not a
    // field of HighLevelNode, precisely so that no node exposes mutable state.
    std::deque<HighLevelNodeId> open_;
    std::vector<std::deque<ConstraintNodeId>> frontier_;
    std::map<std::uint64_t, HighLevelNodeId> explored_;
};

}  // namespace atlas

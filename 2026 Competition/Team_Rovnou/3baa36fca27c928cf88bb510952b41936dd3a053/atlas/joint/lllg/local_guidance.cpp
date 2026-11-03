#include "local_guidance.h"

#include <stdexcept>
#include <utility>

namespace atlas {
namespace {

GuidanceRequest request_for(const LocalGuidanceInput& in, int robot) {
    GuidanceRequest r;
    r.robot = robot;
    r.root = in.roots[static_cast<std::size_t>(robot)];
    r.goal_cell = in.goal_cell[static_cast<std::size_t>(robot)];
    r.task_generation = in.task_generation;
    return r;
}

const GuidanceSeed* seed_for(const LocalGuidanceInput& in, int robot) {
    for (const GuidanceSeed& s : in.seeds) {
        if (s.robot == robot) return &s;
    }
    return nullptr;
}

// A seed becomes a PATH only by being REPLAYED through the grid from the robot's CURRENT
// root. Trusting the stored cells instead would let a seed whose robot has been pushed one
// cell sideways keep claiming the corridor it is no longer in.
bool materialize(const GuidanceSeed& seed, const GuidanceRequest& request, const GridView& grid,
                 int horizon, GuidancePath& out, WarmStartCause& cause) {
    if (seed.goal_cell != request.goal_cell) {
        cause = WarmStartCause::kNewTask;
        return false;
    }
    if (seed.root.cell() != request.root.cell() ||
        seed.root.orientation() != request.root.orientation()) {
        cause = WarmStartCause::kStateDeviation;
        return false;
    }

    GuidancePath p;
    p.robot = request.robot;
    p.task_generation = request.task_generation;
    p.root = request.root;

    int cell = request.root.cell();
    int ori = request.root.orientation();
    int slot = 0;
    for (const Act a : seed.actions) {
        if (slot >= horizon) break;
        GuidanceStep step;
        if (!guidance_step_for(slot, a, cell, ori, grid, step)) {
            // The suffix does not fit the world any more (an FW into a wall, or an NA that
            // is not an action at all). It is REFUSED whole rather than truncated: a suffix
            // that is half true is how a search learns a lie.
            cause = WarmStartCause::kStateDeviation;
            return false;
        }
        cell = step.resulting_cell;
        ori = step.resulting_orientation;
        p.steps.push_back(step);
        ++slot;
    }

    cause = WarmStartCause::kReused;
    out = pad_to_horizon(p, horizon);
    return true;
}

void validate(const LocalGuidanceInput& in) {
    const std::size_t n = in.roots.size();
    if (in.goal_cell.size() != n) {
        throw std::invalid_argument("LocalGuidanceBank: goal_cell does not cover the fleet");
    }
    if (in.order.size() != n) {
        throw std::invalid_argument("LocalGuidanceBank: order does not cover the fleet");
    }
    std::vector<char> seen(n, 0);
    for (const int i : in.order) {
        if (i < 0 || static_cast<std::size_t>(i) >= n) {
            throw std::invalid_argument("LocalGuidanceBank: order names a robot outside the fleet");
        }
        if (seen[static_cast<std::size_t>(i)] != 0) {
            throw std::invalid_argument("LocalGuidanceBank: order is not a permutation");
        }
        seen[static_cast<std::size_t>(i)] = 1;
    }
    for (const GuidanceSeed& s : in.seeds) {
        if (s.robot < 0 || static_cast<std::size_t>(s.robot) >= n) {
            throw std::invalid_argument("LocalGuidanceBank: a seed names a robot outside the fleet");
        }
    }
}

}  // namespace

void GuidanceStats::merge_into(LllgTelemetry& out) const {
    out.guidance_astar_expansions += astar_expansions;
    out.deadline_cuts[static_cast<std::size_t>(LllgStage::kGuidance)] += deadline_cuts;
    out.node_cap_cuts[static_cast<std::size_t>(LllgStage::kGuidance)] += node_cap_cuts;
    out.seed_slots_considered += seed_slots_considered;
    out.seed_slots_reused += seed_slots_reused;
    out.seed_slots_invalidated += seed_slots_invalidated;
    for (std::size_t k = 0; k < warm_start_causes.size(); ++k) {
        out.warm_start_causes[k] += warm_start_causes[k];
    }
    out.guidance_paths += guidance_paths;
    out.reused_paths += reused_paths;
    out.replanned_paths += replanned_paths;
    out.terminal_hold_paths += terminal_hold_paths;
}

LocalGuidanceBank::LocalGuidanceBank(GridView grid, SmallLllgProfile profile)
    : grid_(grid), profile_(profile), search_(grid, profile) {
    cells_ = grid.rows * grid.cols;
}

LocalGuidanceResult LocalGuidanceBank::build(const LocalGuidanceInput& in, GoalDistance& dist,
                                             const Deadline& deadline) {
    validate(in);
    const int n = static_cast<int>(in.roots.size());
    const int horizon = profile_.guidance_horizon;

    LocalGuidanceResult out;
    out.paths.resize(static_cast<std::size_t>(n));
    // Provenance, per robot, from the CLOSED GuidanceOutcome enum. Initialised to what the
    // seeding phase produced, then overwritten by whatever the refinement actually did --
    // so a robot the refinement never reached (the deadline fired) still reports the truth
    // about where its path came from, and the paths ledger closes either way.
    std::vector<GuidanceOutcome> provenance(static_cast<std::size_t>(n),
                                            GuidanceOutcome::kTerminalHold);
    std::vector<char> has_prior(static_cast<std::size_t>(n), 0);

    // ---- 1. SEED. Every robot gets a whole path before ANY robot is refined, so the first
    // robot in the order plans against a full table rather than an empty one.
    for (int i = 0; i < n; ++i) {
        const GuidanceRequest req = request_for(in, i);
        const GuidanceSeed* seed = seed_for(in, i);
        WarmStartCause cause = WarmStartCause::kNoAcceptedSource;
        GuidancePath path;
        bool accepted = false;

        if (seed != nullptr) {
            const long long slots = static_cast<long long>(seed->actions.size());
            out.stats.seed_slots_considered += slots;
            accepted = materialize(*seed, req, grid_, horizon, path, cause);
            if (accepted) {
                out.stats.seed_slots_reused += slots;
            } else {
                out.stats.seed_slots_invalidated += slots;
            }
        }
        out.stats.warm_start_causes[static_cast<std::size_t>(cause)] += 1;

        if (!accepted) path = terminal_hold_path(req, horizon);
        out.paths[static_cast<std::size_t>(i)] = std::move(path);
        has_prior[static_cast<std::size_t>(i)] = accepted ? 1 : 0;
        provenance[static_cast<std::size_t>(i)] =
            accepted ? GuidanceOutcome::kSeedKept : GuidanceOutcome::kTerminalHold;
    }

    // ---- 2. REFINE. One robot at a time, against a table rebuilt WITHOUT it.
    for (int round = 0; round < profile_.refinement_rounds; ++round) {
        for (const int i : in.order) {
            const std::size_t at = static_cast<std::size_t>(i);
            const SoftReservationTable table =
                SoftReservationTable::build(out.paths, horizon, cells_, i);

            GuidanceSearchStats st;
            const GuidancePath* prior = has_prior[at] != 0 ? &out.paths[at] : nullptr;
            GuidancePath next =
                search_.plan(request_for(in, i), dist, table, deadline, prior, st);

            out.stats.astar_expansions += st.expansions;
            if (st.deadline_cut) ++out.stats.deadline_cuts;
            if (st.node_cap_cut) ++out.stats.node_cap_cuts;

            out.paths[at] = std::move(next);
            provenance[at] = st.outcome;
            if (st.outcome != GuidanceOutcome::kTerminalHold) has_prior[at] = 1;
        }
    }

    // ---- 3. LEDGER. Exactly one provenance per path; no `other` bucket to hide in.
    out.stats.guidance_paths = n;
    for (const GuidanceOutcome o : provenance) {
        switch (o) {
            case GuidanceOutcome::kPlanned: ++out.stats.replanned_paths; break;
            case GuidanceOutcome::kSeedKept: ++out.stats.reused_paths; break;
            case GuidanceOutcome::kTerminalHold: ++out.stats.terminal_hold_paths; break;
        }
    }
    return out;
}

}  // namespace atlas

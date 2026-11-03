// LLLG P1 RED -- MAP IDENTITY. Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS. The LLLG port is pinned to exactly two registered
// instances (maze-32-32-2, room-64-64-16). Atlas has no map-name primitive: its
// existing pins are STRUCTURAL predicates (lane structure, exact-field
// availability) and none of them can tell the registered maze-32-32-2 from an
// unknown 32x32 map. If eligibility were derived from a dimension or a cell
// count, an unregistered map of the same shape would silently activate a
// default-OFF mechanism on an instance nobody measured. That is exactly the
// "unsupported maps activate through the cell-count predicate alone" STOP rule
// of the plan (section 11.1).
//
// So the properties pinned here are:
//   1. IDENTITY: the signature is a function of (rows, cols, wall bitmap) and
//      nothing else -- deterministic, allocation-order independent.
//   2. DISCRIMINATION: the same dimensions with a different wall pattern is a
//      DIFFERENT signature, and the same flat bitmap under different dimensions
//      is a different signature too (rows/cols are mixed first).
//   3. THE PIN: both official signatures recompute from the tracked
//      example_problems/** map files to the constants compiled into types.h.
//      example_problems/** is the only admissible source; ./lllg is not.
//   4. REGISTRATION, NOT SHAPE: a synthetic 32x32 (or 64x64) grid that is not a
//      registered signature is NOT eligible, whatever its cell count.
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "geom/box_motion.h"
#include "joint/lllg/telemetry.h"
#include "joint/lllg/types.h"
#include "joint/pibt_views.h"

namespace {

using atlas::Act;
using atlas::EligibleMap;
using atlas::GridView;
using atlas::GuidancePath;
using atlas::GuidanceStep;
using atlas::LllgOutcome;
using atlas::MapSignature;
using atlas::SmallLllgProfile;
using atlas::WarmStartCause;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_types: FAIL: %s\n", what);
    }
}

// One loaded map: the dimensions plus the wall bitmap in the SAME encoding
// src/Grid.cpp produces (1 == wall for '@' and 'T', 0 otherwise), so a signature
// computed here is the signature the binary computes at initialization.
struct LoadedMap {
    bool ok = false;
    int rows = 0;
    int cols = 0;
    std::vector<int> cells;
};

// The unit binary runs from atlas/; the integration/coverage targets may run from
// the repository root. Both roots are tried and a miss is a FAILED check, never a
// silently skipped assertion.
LoadedMap load_map(const std::string& relative) {
    const std::string roots[] = {"../", "", "../../"};
    for (const std::string& root : roots) {
        std::ifstream f(root + relative);
        if (!f.is_open()) continue;

        LoadedMap m;
        std::string line;
        std::getline(f, line);  // type octile
        std::getline(f, line);  // height <rows>
        m.rows = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);  // width <cols>
        m.cols = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);  // map

        m.cells.assign(static_cast<size_t>(m.rows) * static_cast<size_t>(m.cols), 0);
        for (int r = 0; r < m.rows; ++r) {
            if (!std::getline(f, line)) return LoadedMap{};
            if (static_cast<int>(line.size()) < m.cols) return LoadedMap{};
            for (int c = 0; c < m.cols; ++c) {
                const char ch = line[static_cast<size_t>(c)];
                m.cells[static_cast<size_t>(r) * static_cast<size_t>(m.cols) +
                         static_cast<size_t>(c)] = (ch == '@' || ch == 'T') ? 1 : 0;
            }
        }
        m.ok = true;
        return m;
    }
    return LoadedMap{};
}

GridView view_of(const LoadedMap& m) {
    GridView g;
    g.rows = m.rows;
    g.cols = m.cols;
    g.map = &m.cells;
    return g;
}

GridView view_of(int rows, int cols, const std::vector<int>& cells) {
    GridView g;
    g.rows = rows;
    g.cols = cols;
    g.map = &cells;
    return g;
}

// ---------------------------------------------------------------- signature ---

void signature_is_deterministic_and_allocation_independent() {
    std::vector<int> a(16, 0);
    a[5] = 1;
    a[9] = 1;
    // A SECOND vector with the same contents at a different address. The signature
    // must be a function of the VALUES; an address or an allocation order that
    // reached the hash would show up right here.
    std::vector<int> b;
    b.reserve(64);
    for (int i = 0; i < 16; ++i) b.push_back(a[static_cast<size_t>(i)]);

    const MapSignature sa = atlas::map_signature(view_of(4, 4, a));
    const MapSignature sb = atlas::map_signature(view_of(4, 4, b));
    check(sa == sb, "SIGNATURE: equal wall bitmaps at different addresses agree");
    check(sa == atlas::map_signature(view_of(4, 4, a)),
          "SIGNATURE: recomputing the same grid is byte-identical");
    check(sa.rows == 4 && sa.cols == 4, "SIGNATURE: carries its dimensions");
}

void signature_discriminates_walls_and_dimensions() {
    std::vector<int> walls(16, 0);
    walls[5] = 1;
    std::vector<int> other(16, 0);
    other[6] = 1;  // same COUNT of walls, different PATTERN

    const MapSignature s1 = atlas::map_signature(view_of(4, 4, walls));
    const MapSignature s2 = atlas::map_signature(view_of(4, 4, other));
    check(!(s1 == s2), "SIGNATURE: a different wall pattern is a different map");

    // The same flat bitmap read as 2x8 and as 8x2 is a different map. rows/cols are
    // mixed BEFORE the bitmap so the two can never collide.
    std::vector<int> flat(16, 0);
    flat[3] = 1;
    const MapSignature r2x8 = atlas::map_signature(view_of(2, 8, flat));
    const MapSignature r8x2 = atlas::map_signature(view_of(8, 2, flat));
    check(!(r2x8 == r8x2),
          "SIGNATURE: dimensions are mixed first -- 2x8 != 8x2 on one bitmap");
}

// --------------------------------------------------------------- the pin ------

void official_maps_recompute_to_the_pinned_constants() {
    const LoadedMap maze = load_map("example_problems/maze.domain/maps/maze-32-32-2.map");
    const LoadedMap room = load_map("example_problems/room.domain/maps/room-64-64-16.map");
    check(maze.ok, "PIN: maze-32-32-2.map is readable from example_problems/**");
    check(room.ok, "PIN: room-64-64-16.map is readable from example_problems/**");
    if (!maze.ok || !room.ok) return;

    check(maze.rows == 32 && maze.cols == 32, "PIN: maze is 32x32");
    check(room.rows == 64 && room.cols == 64, "PIN: room is 64x64");

    const MapSignature ms = atlas::map_signature(view_of(maze));
    const MapSignature rs = atlas::map_signature(view_of(room));

    // Printed so the registry row (P8) can be filled from a run of THIS test, and
    // so a signature change is a visible, registered profile change.
    std::printf("lllg_types: maze-32-32-2  rows=%d cols=%d wall_hash=0x%016llxULL\n",
                ms.rows, ms.cols, static_cast<unsigned long long>(ms.wall_hash));
    std::printf("lllg_types: room-64-64-16 rows=%d cols=%d wall_hash=0x%016llxULL\n",
                rs.rows, rs.cols, static_cast<unsigned long long>(rs.wall_hash));

    check(ms.wall_hash == atlas::kMazeWallHash,
          "PIN: maze-32-32-2 recomputes to the pinned wall hash");
    check(rs.wall_hash == atlas::kRoomWallHash,
          "PIN: room-64-64-16 recomputes to the pinned wall hash");

    check(atlas::lllg_eligible(ms), "PIN: the registered maze signature is eligible");
    check(atlas::lllg_eligible(rs), "PIN: the registered room signature is eligible");

    const char* mk = atlas::lllg_map_key(ms);
    const char* rk = atlas::lllg_map_key(rs);
    check(mk != nullptr && std::string(mk) == "maze", "PIN: maze resolves to key 'maze'");
    check(rk != nullptr && std::string(rk) == "room", "PIN: room resolves to key 'room'");
}

// ------------------------------------------------------- registration, not shape

void shape_alone_never_activates_the_mechanism() {
    // A 32x32 grid with a DIFFERENT wall pattern: same dimensions, same cell count,
    // comfortably under the 4096 ceiling -- and NOT eligible. Dimension or cell
    // count alone must never activate LLLG (plan section 1.4 / 11.1).
    std::vector<int> synthetic(32 * 32, 0);
    for (int i = 0; i < 32; ++i) synthetic[static_cast<size_t>(i)] = 1;
    const MapSignature ss = atlas::map_signature(view_of(32, 32, synthetic));
    check(!atlas::lllg_eligible(ss),
          "ELIGIBILITY: an unregistered 32x32 map is NOT eligible");
    check(atlas::lllg_map_key(ss) == nullptr,
          "ELIGIBILITY: an unregistered map has no map key");

    std::vector<int> empty64(64 * 64, 0);
    const MapSignature es = atlas::map_signature(view_of(64, 64, empty64));
    check(!atlas::lllg_eligible(es),
          "ELIGIBILITY: an unregistered 64x64 map is NOT eligible");

    // The capability ceiling is a SECOND, defensive conjunct -- both registered
    // signatures already satisfy it, and it can only ever remove eligibility.
    check(atlas::kLllgMaxCells == 4096, "ELIGIBILITY: the capability ceiling is 4096 cells");
    for (const EligibleMap& e : atlas::kLllgEligibleMaps) {
        check(e.sig.rows * e.sig.cols <= atlas::kLllgMaxCells,
              "ELIGIBILITY: every registered signature satisfies the ceiling");
    }
    check(atlas::kLllgEligibleMaps.size() == 2,
          "ELIGIBILITY: exactly two registered signatures");
}

// ---------------------------------------------------------------- profile -----

void profile_hash_is_stable_and_field_sensitive() {
    const SmallLllgProfile a;
    const SmallLllgProfile b;
    check(a.hash() == b.hash(), "PROFILE: two default profiles hash identically");
    check(a.hash() == a.hash(), "PROFILE: the hash is deterministic");
    // S3b registered renames: N1 silences stay-advice (motion-only guided view, _mg) and
    // N3 ships m=2 refinement after its K2 gate passed (the diag-proxy last-20 residual
    // closed completely, m1_mg 53/61 -> m2_mg 61/61). The name is DERIVED from the
    // fields -- it names the mechanism that actually runs.
    check(std::string(a.name()) == "h5_phi8_m2_mg",
          "PROFILE: the pinned registered profile is named h5_phi8_m2_mg");
    check(a.search_horizon == 5 && a.guidance_horizon == 8 &&
              a.refinement_rounds == 2 && a.collision_penalty == 2,
          "PROFILE: the pre-registered values are the defaults");

    SmallLllgProfile horizon = a;
    horizon.search_horizon = 10;
    check(horizon.hash() != a.hash(), "PROFILE: a different horizon is a different profile");
    check(std::string(horizon.name()) != "h5_phi8_m2_mg",
          "PROFILE: a retuned profile may not wear the pinned profile name");

    SmallLllgProfile penalty = a;
    penalty.collision_penalty = 3;
    check(penalty.hash() != a.hash(),
          "PROFILE: a different collision penalty is a different profile");

    SmallLllgProfile caps = a;
    caps.max_high_level_nodes = 4000;
    check(caps.hash() != a.hash(), "PROFILE: a different node cap is a different profile");
}

// -------------------------------------------------------------- closed enums --

void outcome_and_cause_enums_are_closed_and_named() {
    const LllgOutcome outcomes[] = {
        LllgOutcome::kDisabled,   LllgOutcome::kUnsupportedMap,
        LllgOutcome::kUnsupportedSize, LllgOutcome::kDeadline,
        LllgOutcome::kNoCompletePath, LllgOutcome::kIngressRejected,
        LllgOutcome::kContinuity, LllgOutcome::kSelected};
    for (size_t i = 0; i < sizeof(outcomes) / sizeof(outcomes[0]); ++i) {
        const std::string ni = atlas::to_string(outcomes[i]);
        check(!ni.empty(), "OUTCOME: every outcome has a name");
        for (size_t j = i + 1; j < sizeof(outcomes) / sizeof(outcomes[0]); ++j) {
            check(ni != std::string(atlas::to_string(outcomes[j])),
                  "OUTCOME: outcome names are distinct");
        }
    }

    // A CLOSED enum: there is no `other` bucket, so an unrecognized cause cannot be
    // laundered into a count (plan section 5.6).
    const WarmStartCause causes[] = {
        WarmStartCause::kReused,          WarmStartCause::kNewTask,
        WarmStartCause::kStateDeviation,  WarmStartCause::kResidualMismatch,
        WarmStartCause::kGenerationMismatch, WarmStartCause::kProfileChange,
        WarmStartCause::kNoAcceptedSource, WarmStartCause::kUnsupported};
    check(sizeof(causes) / sizeof(causes[0]) ==
              static_cast<size_t>(atlas::kWarmStartCauseCount),
          "CAUSE: kWarmStartCauseCount counts exactly the declared causes");
    for (size_t i = 0; i < sizeof(causes) / sizeof(causes[0]); ++i) {
        const std::string ni = atlas::to_string(causes[i]);
        check(!ni.empty(), "CAUSE: every warm-start cause has a name");
        for (size_t j = i + 1; j < sizeof(causes) / sizeof(causes[0]); ++j) {
            check(ni != std::string(atlas::to_string(causes[j])),
                  "CAUSE: warm-start cause names are distinct");
        }
    }
}

// ------------------------------------------------------------ guidance path ---

void guidance_path_reports_its_first_claim() {
    GuidancePath empty;
    check(empty.first_claimed_cell() == -1,
          "GUIDANCE: an empty path claims nothing (-1), it does not claim cell 0");

    GuidancePath p;
    p.robot = 3;
    GuidanceStep s0;
    s0.action_slot = 0;
    s0.requested_action = Act::FW;
    s0.claimed_cell = 17;
    s0.resulting_cell = 17;
    s0.resulting_orientation = atlas::kEast;
    GuidanceStep s1;
    s1.action_slot = 1;
    s1.requested_action = Act::CR;
    s1.claimed_cell = 17;
    s1.resulting_cell = 17;
    s1.resulting_orientation = atlas::kSouth;
    p.steps.push_back(s0);
    p.steps.push_back(s1);
    check(p.first_claimed_cell() == 17, "GUIDANCE: the first claim is step 0's claimed cell");

    // A rotation CLAIMS the cell it stands in: a cell-only path cannot tell a wait
    // from a rotation, which is why GuidanceStep carries the requested action too.
    check(p.steps[1].requested_action == Act::CR && p.steps[1].resulting_cell == 17,
          "GUIDANCE: a rotation keeps the cell and changes the orientation");
}

// --------------------------------------------------------------- telemetry ----

void the_conservation_laws_refuse_an_impossible_ledger() {
    atlas::LllgTelemetry t;
    check(t.closes(), "LEDGER: an all-zero ledger closes");

    // The whole point of the ladder: a candidate is not a certificate, a certificate is
    // not a publication, and a publication is not a motion the executor ran. A ledger
    // that claims otherwise is REFUSED -- it cannot be reported as effect.
    t.successors_requested = 10;
    t.successors_certified = 6;
    t.successors_selected = 2;
    check(t.closes(), "LEDGER: requested >= certified >= selected closes");

    atlas::LllgTelemetry bad = t;
    bad.successors_certified = 12;  // more certified than were ever requested
    check(!bad.closes(), "LEDGER: certifying more successors than were requested REFUSES");

    atlas::LllgTelemetry pub = t;
    pub.selected_slots = 8;
    pub.published_slots = 8;
    pub.ingress_accepted_slots = 9;  // ingress adopted more than was published
    check(!pub.closes(), "LEDGER: accepting more action slots than were published REFUSES");

    atlas::LllgTelemetry exec = t;
    exec.ingress_accepted_motion = 4;
    exec.staged_motion = 4;
    exec.completed_motion = 5;  // executed more motions than were ever staged
    check(!exec.closes(), "LEDGER: completing more motions than were staged REFUSES");

    // Every eligible seed slot has exactly one fate, and every guidance path exactly one
    // provenance. A closed enum plus an equality is what stops a mechanism that quietly
    // stopped reusing anything from still reporting a healthy total.
    atlas::LllgTelemetry seed = t;
    seed.seed_slots_considered = 10;
    seed.seed_slots_reused = 6;
    seed.seed_slots_invalidated = 3;  // one slot vanished
    check(!seed.closes(), "LEDGER: a seed slot with no fate REFUSES");
    seed.seed_slots_invalidated = 4;
    check(seed.closes(), "LEDGER: reused + invalidated == considered closes");

    atlas::LllgTelemetry paths = t;
    paths.guidance_paths = 5;
    paths.reused_paths = 2;
    paths.replanned_paths = 2;
    paths.terminal_hold_paths = 1;
    check(paths.closes(), "LEDGER: every guidance path has exactly one provenance");
    paths.terminal_hold_paths = 2;
    check(!paths.closes(), "LEDGER: a path counted twice REFUSES");

    atlas::LllgTelemetry cause;
    cause.record(WarmStartCause::kNewTask);
    cause.record(WarmStartCause::kNewTask);
    cause.record(WarmStartCause::kProfileChange);
    check(cause.warm_start_causes[static_cast<size_t>(WarmStartCause::kNewTask)] == 2 &&
              cause.warm_start_causes[static_cast<size_t>(WarmStartCause::kProfileChange)] == 1,
          "LEDGER: warm-start causes count into the closed enum, with no 'other' bucket");
    cause.record(LllgOutcome::kSelected);
    check(cause.outcomes[static_cast<size_t>(LllgOutcome::kSelected)] == 1,
          "LEDGER: the run outcome is a typed count");
}

// ------------------------------------------------------------- pibt views -----

void the_pibt_views_are_absent_by_default() {
    // DEFAULT-OFF is a property of the TYPE here: a default-constructed view carries no
    // vector at all, so a pibt_step handed one has nothing to read and no candidate it
    // could reorder. There is no "empty but present" state to get wrong.
    const atlas::GuidedPreferenceView guided;
    const atlas::ForcedClaimView forced;
    check(guided.preferred_cell == nullptr,
          "VIEWS: a default GuidedPreferenceView offers no guidance");
    check(forced.forced_cell == nullptr,
          "VIEWS: a default ForcedClaimView forces nothing");

    atlas::ClaimWitness w;
    check(w.claimed.empty() && w.candidates.empty(),
          "VIEWS: a fresh witness has decided nothing");
    check(w.forced_honoured == 0 && w.forced_rejected == 0 &&
              w.guided_ranked_first == 0 && w.guided_changed_order == 0,
          "VIEWS: a fresh witness counts nothing");

    // The witness must carry the RANKED candidate list, not just the winner: the LaCAM
    // constraint tree builds its next sibling from the alternatives the ranking
    // CONSIDERED, and a witness that reported only claimed[] would force the tree to
    // re-derive the candidate set -- a second, drifting copy of the ranking rule.
    w.claimed = {5, 6};
    w.candidates = {{5, 4, 9}, {6}};
    check(w.candidates[0].size() == 3 && w.candidates[0][0] == w.claimed[0],
          "VIEWS: the witness reports the ranked alternatives, winner first");
}

}  // namespace

int main() {
    signature_is_deterministic_and_allocation_independent();
    signature_discriminates_walls_and_dimensions();
    official_maps_recompute_to_the_pinned_constants();
    shape_alone_never_activates_the_mechanism();
    profile_hash_is_stable_and_field_sensitive();
    outcome_and_cause_enums_are_closed_and_named();
    guidance_path_reports_its_first_claim();
    the_conservation_laws_refuse_an_impossible_ledger();
    the_pibt_views_are_absent_by_default();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_types: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_types: OK (%d checks)\n", g_checks);
    return 0;
}

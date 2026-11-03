#pragma once
// atlas::lllg -- the IMMUTABLE VALUE VOCABULARY of the windowed LaCAM + Local
// Guidance port. Framework-FREE: standard library + atlas headers only. Every type
// here is a value: constructed once, read many times, never mutated in place.
//
// MAP IDENTITY IS THE LOAD-BEARING TYPE IN THIS FILE.
//
// The mechanism is pinned to exactly two registered instances (maze-32-32-2,
// room-64-64-16) and is default-OFF even on them until their own gates pass. Atlas
// has no map-name primitive: `lane_pinned_` and `big_map` are STRUCTURAL predicates
// (lane structure, exact-field availability) and neither can tell the registered
// maze-32-32-2 from an unknown 32x32 map. So eligibility gets an explicit identity --
// a hash of the wall bitmap -- and a capability ceiling as a SECOND, defensive
// conjunct. A dimension, a cell count, or a robot count may never activate this
// mechanism on its own: that is a STOP condition, not a preference. An unknown 64x64
// map stays unsupported until it is separately registered and separately measured.
//
// The two pinned constants below were recomputed from the tracked example_problems/**
// map files by tests/unit/lllg_types_test.cpp, which prints them and asserts them.
// example_problems/** is the only admissible source; the ./lllg reference is design
// provenance and is never an asset, an include, or a link.
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "../../core/action.h"       // Act
#include "../../core/robot_state.h"  // BoundaryState, RobotState
#include "../../geom/box_motion.h"   // GridView

namespace atlas {

// FNV-1a 64, the hashing discipline already used by core/plan_generation.h. Integer
// only: no address, no allocation order, no wall-clock, no float can reach a key.
inline constexpr std::uint64_t kLllgFnvOffsetBasis = 1469598103934665603ull;
inline constexpr std::uint64_t kLllgFnvPrime = 1099511628211ull;

inline std::uint64_t lllg_fnv1a_byte(std::uint64_t h, std::uint8_t b) {
    h ^= static_cast<std::uint64_t>(b);
    h *= kLllgFnvPrime;
    return h;
}

// Little-endian, all eight bytes always mixed, so a short value can never hash as a
// prefix of a longer one.
inline std::uint64_t lllg_fnv1a_u64(std::uint64_t h, std::uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        h = lllg_fnv1a_byte(h, static_cast<std::uint8_t>(v & 0xffu));
        v >>= 8;
    }
    return h;
}

// ------------------------------------------------------------- map identity ----

struct MapSignature {
    int rows = 0;
    int cols = 0;
    std::uint64_t wall_hash = 0;

    constexpr bool operator==(const MapSignature& o) const {
        return rows == o.rows && cols == o.cols && wall_hash == o.wall_hash;
    }
    constexpr bool operator!=(const MapSignature& o) const { return !(*this == o); }
};

// rows and cols are mixed BEFORE the bitmap, so the same flat wall vector read as 2x8
// and as 8x2 can never collide. The wall bit follows the one convention in this repo
// (geom/box_motion.h, src/Grid.cpp): map[c] == 1 is a WALL, anything else is free.
inline MapSignature map_signature(const GridView& grid) {
    MapSignature s;
    s.rows = grid.rows;
    s.cols = grid.cols;

    std::uint64_t h = kLllgFnvOffsetBasis;
    h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(static_cast<std::int64_t>(grid.rows)));
    h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(static_cast<std::int64_t>(grid.cols)));
    if (grid.map != nullptr) {
        const std::vector<int>& cells = *grid.map;
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(cells.size()));
        for (std::size_t i = 0; i < cells.size(); ++i) {
            h = lllg_fnv1a_byte(h, cells[i] == 1 ? std::uint8_t{1} : std::uint8_t{0});
        }
    }
    s.wall_hash = h;
    return s;
}

// The capability ceiling, in cells. room-64-64-16 is 64x64 = 4096, so 4096 is the
// smallest honest boundary that covers both requested instances. It is a CEILING on
// what the mechanism is allowed to attempt -- never a reason to attempt anything.
inline constexpr int kLllgMaxCells = 4096;

// Recomputed from example_problems/** by tests/unit/lllg_types_test.cpp. A change to
// either constant is a registered profile change (measurement registry, P8), never a
// silent retune.
inline constexpr std::uint64_t kMazeWallHash = 0x08c5542ab752b445ULL;  // maze-32-32-2
inline constexpr std::uint64_t kRoomWallHash = 0x1015bc6e8ff0904fULL;  // room-64-64-16

struct EligibleMap {
    MapSignature sig;
    const char* key;  // "maze" / "room" -- the registry's map key, not a file name
};

inline constexpr std::array<EligibleMap, 2> kLllgEligibleMaps = {{
    EligibleMap{MapSignature{32, 32, kMazeWallHash}, "maze"},
    EligibleMap{MapSignature{64, 64, kRoomWallHash}, "room"},
}};

// Eligible == a REGISTERED signature AND within the capability ceiling. Both conjuncts
// are required and neither is sufficient: the registration is what stops an unknown map
// of a familiar shape from activating, and the ceiling is the defensive backstop.
inline bool lllg_eligible(const MapSignature& s) {
    const long long cells = static_cast<long long>(s.rows) * static_cast<long long>(s.cols);
    if (cells <= 0 || cells > kLllgMaxCells) return false;
    for (const EligibleMap& e : kLllgEligibleMaps) {
        if (e.sig == s) return true;
    }
    return false;
}

// nullptr when the map is not eligible. A caller that wants to distinguish
// `unsupported_map` from `unsupported_size` for the banner compares the cell count
// against kLllgMaxCells itself; this function answers only "which registered map".
inline const char* lllg_map_key(const MapSignature& s) {
    if (!lllg_eligible(s)) return nullptr;
    for (const EligibleMap& e : kLllgEligibleMaps) {
        if (e.sig == s) return e.key;
    }
    return nullptr;
}

// THE S3b PIN. A pin is a CONCLUSION, derived per signature from a measured remote
// verdict, never a prediction from a map property (the standing rule this repo has
// re-learned more than once). maze-32-32-2 is pinned ON by the S3b registry row:
// remote same-binary paired ABBA at profile h5_phi8_m2_mg, +26.25 tasks (+9.70%),
// 95% CI [+17.87,+34.63], 8/8 seeds, p=.0078, all truth gates clean, engagement
// banner-asserted. Both maze-32-32-2 [0] and room-64-64-16 [1] are pinned: each
// returned an isolated same-binary remote ABBA WIN with the whole 95% CI above zero.
// maze: A 270.6 vs B 296.9, +9.70%, CI [+17.87,+34.63], 8/8, p=.0078 (6ccedea).
// room: A 213.0 vs B 294.8, +38.38%, CI [+61.81,+101.69], 8/8, p=.0078 (019721d);
//       truth gates clean, engagement 8/8, active 8/8. Evidence lllg_room_abba/.
// An unregistered signature can never be pinned. The env knob overrides in both
// directions -- the bridge resolves an UNSET knob to this pin, the exact
// map-conditional fallback the lanes already use. Key identity is pointer identity
// into kLllgEligibleMaps, so no string comparison is needed.
inline bool lllg_pinned_on(const MapSignature& s) {
    const char* k = lllg_map_key(s);
    return k == kLllgEligibleMaps[0].key || k == kLllgEligibleMaps[1].key;  // maze + room
}

// ----------------------------------------------------------------- profile -----

// The initial profile is pre-registered and frozen BEFORE any score is observed. A
// different horizon, refinement count, or collision weight is a new registered node
// with a new same-binary comparison -- not a tuning knob.
struct SmallLllgProfile {
    int search_horizon = 5;    // high-level depth, in ACTION SLOTS (not simulator ticks)
    int guidance_horizon = 8;  // guidance window, in ACTION SLOTS
    int refinement_rounds = 2;
    int collision_penalty = 2;  // integer; the reference --lg_collision_cost default
    // N1 (S3b, the proven X2 arm): the guided view hands PIBT a preference only when the
    // guidance first step claims a REAL cell that DIFFERS from the path root -- stay-advice
    // becomes silence, never a claim. Only Act::W ever claims the robot's own cell, so this
    // silences exactly wait/terminal-hold advice while keeping FW and rotation advice.
    // Default ON: the un-silenced shape stays reachable for diagnostics only.
    bool motion_only_guidance = true;
    long long max_high_level_nodes = 2000;
    long long max_constraint_nodes = 20000;
    long long max_guidance_expansions = 200000;

    std::uint64_t hash() const {
        std::uint64_t h = kLllgFnvOffsetBasis;
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(search_horizon));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(guidance_horizon));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(refinement_rounds));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(collision_penalty));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(max_high_level_nodes));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(max_constraint_nodes));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(max_guidance_expansions));
        h = lllg_fnv1a_u64(h, motion_only_guidance ? 1u : 0u);
        return h;
    }

    // The REGISTERED profile name, DERIVED from the fields so the label can never lie
    // about the mechanism that ran: a banner that prints h5_phi8_m1 while running
    // something else is how a retune is laundered into an old result's provenance.
    // h5_phi8_m{1,2} names the pre-registered shape; the _mg suffix names the
    // motion-only guided view (N1). Any other field drift is "custom" -- an
    // unregistered profile has no registered name to wear. hash() is the identity;
    // this is only its label.
    const char* name() const {
        SmallLllgProfile ref;  // the pre-registered defaults, m and mg varied below
        ref.refinement_rounds = refinement_rounds;
        ref.motion_only_guidance = motion_only_guidance;
        if (*this != ref) return "custom";
        if (refinement_rounds == 1) return motion_only_guidance ? "h5_phi8_m1_mg" : "h5_phi8_m1";
        if (refinement_rounds == 2) return motion_only_guidance ? "h5_phi8_m2_mg" : "h5_phi8_m2";
        return "custom";
    }

    bool operator==(const SmallLllgProfile& o) const { return hash() == o.hash(); }
    bool operator!=(const SmallLllgProfile& o) const { return !(*this == o); }
};

// ------------------------------------------------------------ closed enums -----

enum class LllgOutcome {
    kDisabled,
    kUnsupportedMap,
    kUnsupportedSize,
    kDeadline,
    kNoCompletePath,
    kIngressRejected,
    kContinuity,
    kSelected,
};
inline constexpr int kLllgOutcomeCount = 8;

inline const char* to_string(LllgOutcome o) {
    switch (o) {
        case LllgOutcome::kDisabled: return "disabled";
        case LllgOutcome::kUnsupportedMap: return "unsupported_map";
        case LllgOutcome::kUnsupportedSize: return "unsupported_size";
        case LllgOutcome::kDeadline: return "deadline";
        case LllgOutcome::kNoCompletePath: return "no_complete_path";
        case LllgOutcome::kIngressRejected: return "ingress_rejected";
        case LllgOutcome::kContinuity: return "continuity";
        case LllgOutcome::kSelected: return "selected";
    }
    return "?";
}

// A CLOSED enum. There is no `other` bucket and there will not be one: an
// unrecognized warm-start cause is a REFUSE, because a bucket named `other` is where
// a mechanism that has quietly stopped reusing anything goes to hide.
enum class WarmStartCause {
    kReused,
    kNewTask,
    kStateDeviation,
    kResidualMismatch,
    kGenerationMismatch,
    kProfileChange,
    kNoAcceptedSource,
    kUnsupported,
};
inline constexpr int kWarmStartCauseCount = 8;

inline const char* to_string(WarmStartCause c) {
    switch (c) {
        case WarmStartCause::kReused: return "reused";
        case WarmStartCause::kNewTask: return "new_task";
        case WarmStartCause::kStateDeviation: return "state_deviation";
        case WarmStartCause::kResidualMismatch: return "residual_mismatch";
        case WarmStartCause::kGenerationMismatch: return "generation_mismatch";
        case WarmStartCause::kProfileChange: return "profile_change";
        case WarmStartCause::kNoAcceptedSource: return "no_accepted_source";
        case WarmStartCause::kUnsupported: return "unsupported";
    }
    return "?";
}

// ---------------------------------------------------------------- guidance -----

// A cell-only path cannot tell a WAIT from a ROTATION -- both keep the cell -- and in
// an oriented action model that is the difference between a robot that is about to
// leave and one that is not. So a guidance step carries the requested ACTION and the
// resulting ORIENTATION, not just the cell.
struct GuidanceStep {
    int action_slot = 0;
    Act requested_action = Act::W;
    int claimed_cell = -1;
    int resulting_cell = -1;
    int resulting_orientation = 0;
};

struct GuidancePath {
    int robot = -1;
    std::uint64_t task_generation = 0;
    BoundaryState root{-1, 0};
    std::vector<GuidanceStep> steps;

    // -1, never 0: an empty path claims NOTHING, and a mechanism that reported cell 0
    // for "nothing" would put every unguided robot in the top-left corner.
    int first_claimed_cell() const {
        return steps.empty() ? -1 : steps[0].claimed_cell;
    }
};

// ----------------------------------------------------------- configuration -----

// The immutable search configuration. It does not own or mutate live executor state:
// it is produced from the controller's planning snapshot AFTER the existing
// residual/committed-action reconciliation, and the search only reads it.
struct LllgConfiguration {
    std::vector<RobotState> states;  // full oriented state per robot at this boundary
    std::vector<char> arrived;       // per robot: has visited its CURRENT errand here
    std::uint64_t task_generation = 0;  // digest of the goal vector this search rooted on
    std::uint64_t digest = 0;           // set by config_key.h; the stable identity
};

}  // namespace atlas

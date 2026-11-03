#pragma once
// LLLG mechanism counters and the CONSERVATION LAWS that make them readable.
// Framework-FREE, header-only, additive, aggregate.
//
// WHY THE LAWS ARE A PREDICATE AND NOT PROSE. This campaign has twice shipped a
// mechanism that "engaged" -- built its structure, ran its search, incremented its
// counters -- and moved nothing, because the counters it incremented stopped at the
// planner and were read as executor effect. So every quantity here names its UNIT
// (nodes, action_slots, motions, robot_ticks), no ratio ever divides two different
// units, and closes() asserts the section-9 inequalities that connect them:
//
//   requested >= certified >= selected      a candidate is not a certificate
//   selected  >= published >= accepted      a certificate is not a publication
//   accepted_motion >= staged >= completed  a publication is not a motion executed
//
// If closes() is false the run's LLLG numbers are not interpretable, whatever the
// score did. It is a REFUSE, not a warning.
//
// The warm-start causes are an array over the CLOSED WarmStartCause enum. There is no
// `other` bucket, so a seed that stopped being reusable for a reason nobody enumerated
// cannot be quietly absorbed into a total that still looks healthy.
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "types.h"  // WarmStartCause, LllgOutcome, kWarmStartCauseCount

namespace atlas {

// The typed stages a bound can cut. Every cut is attributed: "the deadline fired" is
// not a finding, "the deadline fired inside guidance refinement" is.
enum class LllgStage {
    kWarmStart,
    kGuidance,
    kSuccessor,
    kHighLevel,
    kPublish,
};
inline constexpr int kLllgStageCount = 5;

inline const char* to_string(LllgStage s) {
    switch (s) {
        case LllgStage::kWarmStart: return "warm_start";
        case LllgStage::kGuidance: return "guidance";
        case LllgStage::kSuccessor: return "successor";
        case LllgStage::kHighLevel: return "high_level";
        case LllgStage::kPublish: return "publish";
    }
    return "?";
}

struct LllgTelemetry {
    // ---- 9.1 search work -------------------------------------------- [nodes] ----
    long long high_level_nodes_created = 0;
    long long high_level_nodes_expanded = 0;
    long long low_level_constraints_created = 0;
    long long low_level_constraints_expanded = 0;
    long long low_level_constraints_rejected = 0;
    long long duplicate_configurations = 0;
    long long guidance_astar_expansions = 0;
    long long pibt_calls = 0;
    long long pibt_nodes = 0;
    long long pibt_pushes = 0;
    long long certificate_demotions = 0;
    long long peak_arena_bytes = 0;

    // The successor ladder. THE unit here is a joint successor, and the three counters
    // are nested by construction: a successor is REQUESTED of the generator, survives
    // (or does not survive) the certificate, and is then SELECTED (or not) by the
    // high-level search. Reporting only the first would call a search that certified
    // nothing "engaged".
    long long successors_requested = 0;
    long long successors_certified = 0;
    long long successors_selected = 0;

    // Cuts, by bound and by typed stage.
    std::array<long long, kLllgStageCount> deadline_cuts{};
    std::array<long long, kLllgStageCount> node_cap_cuts{};
    std::array<long long, kLllgStageCount> memory_cap_cuts{};

    // ---- 9.2 guidance engagement ------------------------- [action_slots/paths] ---
    long long seed_slots_considered = 0;
    long long seed_slots_reused = 0;
    long long seed_slots_invalidated = 0;
    std::array<long long, kWarmStartCauseCount> warm_start_causes{};

    long long guidance_paths = 0;
    long long reused_paths = 0;
    long long replanned_paths = 0;
    long long terminal_hold_paths = 0;

    long long rankings_changed_by_guidance = 0;
    long long guided_first_choices_requested = 0;
    long long guided_first_choices_certified = 0;

    // ---- 9.3 writeback and execution ---------------------------------------------
    long long selected_slots = 0;         // [action_slots] chosen by the high level
    long long published_slots = 0;        // [action_slots] handed to ingress
    long long ingress_accepted_slots = 0; // [action_slots] ingress adopted

    long long ingress_accepted_motion = 0;  // [motions]
    long long staged_motion = 0;            // [motions]
    long long completed_motion = 0;         // [motions]

    long long wait_slots_consumed = 0;    // [action_slots] LLLG W schedule slots
    long long executed_go_robot_ticks = 0;  // [robot_ticks] under an accepted LLLG gen
    long long continuity_uses = 0;
    std::array<long long, kLllgOutcomeCount> outcomes{};

    // ---- N2 (S3b) acceptance guard + hold-streak visibility ------- [windows] ----
    // Both are CROSS-WINDOW state owned by the CONTROLLER and stamped into each
    // window's account after the dispatch decision; the planner never writes them.
    //   guard_rejections: RUNNING TOTAL of complete LLLG plans the acceptance guard
    //     refused because their per-slot motion supply fell below the continuity
    //     rollout's. A total (not a 0/1 per window) because the print site fires on
    //     a cadence, and a rejection between prints must not vanish.
    //   hold_streak_max: fleet max of the CURRENT per-robot count of consecutive
    //     PUBLISHED windows with an errand and no motion. The all-wait detector is
    //     structurally blind to an 87% hold (all_wait_streak_max stayed 0 through
    //     the entire S3 collapse); this is the per-robot instrument that is not.
    long long guard_rejections = 0;
    long long hold_streak_max = 0;

    void record(WarmStartCause c) {
        warm_start_causes[static_cast<std::size_t>(c)] += 1;
    }
    void record(LllgOutcome o) { outcomes[static_cast<std::size_t>(o)] += 1; }

    // The section 9 conservation laws, as ONE predicate. Each line compares counters of
    // ONE unit; nothing here divides nodes by action slots.
    bool closes() const {
        // A candidate is not a certificate; a certificate is not a selection. [nodes]
        if (successors_requested < successors_certified) return false;
        if (successors_certified < successors_selected) return false;
        // A selection is not a publication; a publication is not an adoption.
        // [action_slots]
        if (selected_slots < published_slots) return false;
        if (published_slots < ingress_accepted_slots) return false;
        // An adopted motion is not a staged one; a staged one is not an executed one.
        // [motions]
        if (ingress_accepted_motion < staged_motion) return false;
        if (staged_motion < completed_motion) return false;
        // Every eligible seed slot has exactly one fate. [action_slots]
        if (seed_slots_considered != seed_slots_reused + seed_slots_invalidated) return false;
        // Every guidance path has exactly one provenance. [paths]
        if (guidance_paths != reused_paths + replanned_paths + terminal_hold_paths) {
            return false;
        }
        // A guided first choice cannot be certified more often than it was requested.
        if (guided_first_choices_requested < guided_first_choices_certified) return false;
        return true;
    }
};

// N0d (S3b): the [ATLAS:HOLD] source token. The solver's hold ledger (pibt.cpp
// record_outcome) and the derived one (lllg/planner.cpp derive_hold_ledger) count
// held_contended by DIFFERENT rules; the token makes every printed ledger name which
// rule wrote it, so an A/B of mixed-meaning counters is refusable at grep time.
inline const char* hold_src_token(bool derived) { return derived ? "derived" : "solver"; }

// N0c (S3b GAP3): format ONE window's [ATLAS:LLLG] account. Returns the byte count
// written, or 0 -- and an empty buffer -- when LLLG is INACTIVE: the OFF path gains no
// line, so the OFF golden and every existing log parser stay untouched. Fields are the
// window's engagement ladder, the exact quantities the N1 validation gate reads
// (gfc_req must FALL into the motion-only band before any score is read).
inline int format_lllg_line(char* buf, std::size_t cap, bool active, LllgOutcome outcome,
                            const LllgTelemetry& t) {
    if (!active) {
        if (cap > 0) buf[0] = '\0';
        return 0;
    }
    const int n = std::snprintf(
        buf, cap,
        "[ATLAS:LLLG] owner=planner outcome=%s guidance_paths=%lld replanned=%lld "
        "terminal_hold=%lld gfc_req=%lld gfc_cert=%lld seed_slots_reused=%lld "
        "high_level_nodes=%lld successors_certified=%lld continuity_uses=%lld "
        "guard_rejections=%lld hold_streak_max=%lld",
        to_string(outcome), t.guidance_paths, t.replanned_paths, t.terminal_hold_paths,
        t.guided_first_choices_requested, t.guided_first_choices_certified,
        t.seed_slots_reused, t.high_level_nodes_created, t.successors_certified,
        t.continuity_uses, t.guard_rejections, t.hold_streak_max);
    return n > 0 ? n : 0;
}

}  // namespace atlas

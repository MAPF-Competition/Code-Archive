#pragma once
// Canonical Atlas action vocabulary. This header owns THE ONE numeric mirror of
// the protected framework's `enum Action {FW,CR,CCR,W,NA}`; geom/action_tube.h
// includes this file instead of redefining the enum, so there is exactly one
// definition of `atlas::Act` and its integer codes cannot drift.
//
// On top of the enum it defines three DISTINCT intents that the 2026 rules keep
// separate (A0 section 2.2): a planner route step, a staged queue entry, and a
// per-tick command. All three can look like a "wait", and conflating them is a
// real defect; the type system below makes it impossible to pass one where
// another is meant.
#include <stdexcept>

namespace atlas {

// Identical integer codes to inc/common.h `enum Action {FW,CR,CCR,W,NA}`, so a
// framework value round-trips through static_cast without a lookup table.
enum class Act : int { FW = 0, CR = 1, CCR = 2, W = 3, NA = 4 };

inline constexpr int kActMin = 0;
inline constexpr int kActMax = 4;

// A raw integer is a valid action code only inside the documented 0..4 range.
constexpr bool is_action_code(int v) { return v >= kActMin && v <= kActMax; }

// FW, CR, and CCR are the d-tick motion actions; W and NA are not.
constexpr bool is_motion(Act a) {
    return a == Act::FW || a == Act::CR || a == Act::CCR;
}

constexpr int to_int(Act a) { return static_cast<int>(a); }

// Validated inverse of to_int. An out-of-range code is rejected rather than
// coerced into a bogus enumerator: nothing crossing the framework boundary may
// smuggle an unknown value into the action vocabulary.
inline Act from_int(int v) {
    if (!is_action_code(v)) {
        throw std::out_of_range("atlas::from_int: action code out of range 0..4");
    }
    return static_cast<Act>(v);
}

// Banner/telemetry name. Never parsed; presentation only.
inline const char* name(Act a) {
    switch (a) {
        case Act::FW: return "FW";
        case Act::CR: return "CR";
        case Act::CCR: return "CCR";
        case Act::W: return "W";
        case Act::NA: return "NA";
    }
    return "?";
}

// --- Three distinct "wait-capable" intents that must never be interchanged ----
//
//   RouteAction  planner level: a spatial motion step (FW/CR/CCR), or a planner
//                W that is a TEMPORAL HINT with no spatial route edge.
//   StagedEntry  executor queue: a motion consumed over d successful ticks, or a
//                staged W consumed by exactly ONE actual wait tick (no counter
//                progress).
//   TickCommand  per-tick command: GO attempts the staged front action; STOP
//                pauses the current staged action WITHOUT consuming its queue
//                entry (a revealed delay behaves the same for the counter).
//
// None of these implicitly converts to another (or to Act), so a hint cannot be
// staged and a STOP cannot be mistaken for a staged wait. Each type is immutable
// after construction: no setters, private data.

class RouteAction {
public:
    // A spatial route step. Only the motion actions are spatial edges; passing W
    // or NA here is a category error and is rejected.
    static RouteAction motion(Act a) {
        if (!atlas::is_motion(a)) {
            throw std::invalid_argument("RouteAction::motion requires FW/CR/CCR");
        }
        return RouteAction(a, false);
    }
    // A planner W: a temporal ordering hint, not a spatial route edge.
    static RouteAction wait_hint() { return RouteAction(Act::W, true); }

    bool is_wait_hint() const { return is_hint_; }
    bool is_motion() const { return !is_hint_; }
    // The underlying action (a motion when is_motion(), otherwise W). A hint is
    // not a spatial edge; callers must consult is_wait_hint() before treating it
    // as one.
    Act action() const { return action_; }

private:
    RouteAction(Act a, bool is_hint) : action_(a), is_hint_(is_hint) {}
    Act action_;
    bool is_hint_;
};

class StagedEntry {
public:
    // A staged motion, consumed over d successful ticks.
    static StagedEntry motion(Act a) {
        if (!atlas::is_motion(a)) {
            throw std::invalid_argument("StagedEntry::motion requires FW/CR/CCR");
        }
        return StagedEntry(a, false);
    }
    // A staged W: consumed by exactly one actual wait tick, no counter progress.
    static StagedEntry wait() { return StagedEntry(Act::W, true); }

    bool is_wait() const { return is_wait_; }
    bool is_motion() const { return !is_wait_; }
    Act action() const { return action_; }

private:
    StagedEntry(Act a, bool is_wait) : action_(a), is_wait_(is_wait) {}
    Act action_;
    bool is_wait_;
};

// GO advances/attempts the staged front; STOP pauses without consuming it.
enum class TickCommand : int { GO = 0, STOP = 1 };

inline const char* name(TickCommand c) {
    return c == TickCommand::GO ? "GO" : "STOP";
}

}  // namespace atlas

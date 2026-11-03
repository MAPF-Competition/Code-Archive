#pragma once
// ============================================================================
// OP1 DEFINITIVE DISCRIMINATOR (LORR_OPGEN_VAR, default OFF) — op-track OP1.
//
// The tickdump funnel proved EPIBT's op acceptance is DISTANCE-ONLY
// (turn_pen=flow_pen=0 on accepted ops) while the candidate pool is
// differentiated (acc% 6-8%). It could not tell whether the low acc% is
// objective-driven (H-B headroom) or feasibility-driven (collision, a ceiling).
//
// This resolves it. For each op ADOPTION, among the reachable candidates that
// TIE the adopted op on distance (h_key), it asks: is there a lower-ROTATION
// alternative the distance-only objective discarded? Rotation is the dimension
// OP0 flagged (accepted ops rotate freely, turn_pen ignored) and the SM2(b) /
// H-C lesson says guidance/rotation belongs at the TIE level, not the primary
// key. So rotation headroom among distance-tied ops is exactly the OP2 target.
//
//   rot_headroom fraction ~ 0  -> distance-tied ops are rotation-identical
//                                 -> feasibility-bound -> bank OP2/OP3.
//   rot_headroom fraction > 0  -> a tie-level rotation-aware objective would
//                                 pick differently -> H-B survives -> go.
//
// Emitted as [OPGENVAR] per plan(). Header-only, framework-free (pure ints);
// observe() is a pure function pinned by tests/op_gen_var_test.cpp.
// ============================================================================

#include <cstdlib>
#include <cstring>
#include <ostream>
#include <vector>

namespace DPFork {
namespace OpGenVar {

inline bool enabled() {
    static const int v = [] {
        const char* p = std::getenv("LORR_OPGEN_VAR");
        if (p == nullptr) return 0;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    return v != 0;
}

// One reachable candidate op: its ranking distance key and its rotation count
// (number of CR/CCR actions — knob-independent, so the measurement holds
// whether or not the straightness/turn knobs are on).
struct Cand {
    long long h_key = 0;
    int rot = 0;
};

struct Obs {
    bool tied2 = false;        // >= 2 candidates tie the adopted distance key
    bool rot_headroom = false; // a distance-tied candidate rotates strictly less
    int rot_saved = 0;         // adopted_rot - min tied rot (0 if no headroom)
};

// Among `cands` tying `adopted_hkey`, is there a lower-rotation alternative?
inline Obs observe(long long adopted_hkey, int adopted_rot,
                   const std::vector<Cand>& cands) {
    Obs o;
    int tied = 0;
    int min_rot = adopted_rot;
    for (const Cand& c : cands) {
        if (c.h_key == adopted_hkey) {
            ++tied;
            if (c.rot < min_rot) min_rot = c.rot;
        }
    }
    o.tied2 = tied >= 2;
    if (min_rot < adopted_rot) {
        o.rot_headroom = true;
        o.rot_saved = adopted_rot - min_rot;
    }
    return o;
}

// Process-wide accumulator over a plan() call (reset at plan start, emitted at
// plan end). Single-threaded: EPIBT select() runs on the planner thread.
struct Accum {
    long long sel = 0;          // adoptions measured
    long long tied2 = 0;        // adoptions with >= 2 distance-tied candidates
    long long rot_headroom = 0; // adoptions where a tied op rotates less
    long long rot_saved = 0;    // total rotations a tie-level objective could save
};

inline Accum& accum() {
    static Accum a;
    return a;
}

inline void reset() { accum() = Accum{}; }

inline void record(const Obs& o) {
    Accum& a = accum();
    ++a.sel;
    if (o.tied2) ++a.tied2;
    if (o.rot_headroom) ++a.rot_headroom;
    a.rot_saved += o.rot_saved;
}

inline void emit(std::ostream& out, int tick) {
    const Accum& a = accum();
    out << "[OPGENVAR] tick=" << tick << " sel=" << a.sel
        << " tied2=" << a.tied2 << " rot_headroom=" << a.rot_headroom
        << " rot_saved=" << a.rot_saved << '\n';
}

}  // namespace OpGenVar
}  // namespace DPFork

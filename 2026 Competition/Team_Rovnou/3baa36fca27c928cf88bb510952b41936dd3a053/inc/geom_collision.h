// Continuous swept-box collision predicate — the EXACT geometry the framework's
// ActionModel uses to decide MAPF-T (geometric, square non-rotating safety
// bubble, continuous motion) collisions, extracted verbatim from
// src/ActionModel.cpp (anon namespace, lines 8-208) into a shared header so the
// geometric-BTPG bi-clearance detector uses the IDENTICAL predicate with ZERO
// drift. A point/vertex-edge approximation is NECESSARY-BUT-NOT-SUFFICIENT under
// swept boxes (the gap behind the 2026-06-11 invalid-actions incident), so the
// switchable-bi-pair certificate MUST be computed with this exact swept test.
//
// Header-only, std-only, no framework dependency (geometry only). ActionModel.cpp
// is to be folded onto this header (replace its anon-ns copies with an include)
// in the detector increment — that fold is a behavior-neutral framework touch;
// until then this is the canonical copy and geom_collision_test pins its
// behavior so any future ActionModel divergence is caught.
#ifndef DPFORK_GEOM_COLLISION_H
#define DPFORK_GEOM_COLLISION_H

#include <algorithm>
#include <cmath>

namespace DPFork {
namespace Geom {

// A box of side `size` translating linearly from (x0,y0) to (x1,y1) over the
// unit action interval t in [0,1]. The box anchors at its lower corner and spans
// [x, x+size] x [y, y+size]; it does NOT rotate (orientation never enters here),
// exactly mirroring the rule that the safety bubble does not rotate with the
// robot. A held/rotating agent is encoded with x0==x1 && y0==y1 (static box).
struct BoxMotion {
    float x0 = 0.0f;
    float y0 = 0.0f;
    float x1 = 0.0f;
    float y1 = 0.0f;
    float size = 0.0f;
};

struct Rect {
    float min_x = 0.0f;
    float min_y = 0.0f;
    float max_x = 0.0f;
    float max_y = 0.0f;
};

// Axis-aligned bound of the whole swept motion (broad phase).
inline Rect make_swept_rect(const BoxMotion& m) {
    Rect r;
    r.min_x = std::min(m.x0, m.x1);
    r.min_y = std::min(m.y0, m.y1);
    r.max_x = std::max(m.x0, m.x1) + m.size;
    r.max_y = std::max(m.y0, m.y1) + m.size;
    return r;
}

// Open-interval overlap: shared boundary (touching) is NOT an overlap.
inline bool rects_overlap(const Rect& a, const Rect& b) {
    return (a.min_x < b.max_x && a.max_x > b.min_x && a.min_y < b.max_y &&
            a.max_y > b.min_y);
}

// 1-D continuous overlap window of d(t)=d0+dv*t against the open band
// (lower, upper), with an eps shrink so exact touching does not register as
// overlap. Returns false if the open interval is empty; else [out_t0,out_t1].
inline bool intersect_open_linear_interval(float d0, float dv, float lower,
                                           float upper, float& out_t0,
                                           float& out_t1) {
    const float eps = 1e-6f;
    if (dv > -eps && dv < eps) {
        if (d0 > lower + eps && d0 < upper - eps) {
            out_t0 = 0.0f;
            out_t1 = 1.0f;
            return true;
        }
        return false;
    }

    float t0 = (lower - d0) / dv;
    float t1 = (upper - d0) / dv;
    if (t0 > t1) std::swap(t0, t1);

    const float teps = eps / std::fabs(dv);
    t0 += teps;
    t1 -= teps;

    out_t0 = std::max(0.0f, t0);
    out_t1 = std::min(1.0f, t1);
    return out_t0 <= out_t1;
}

// True iff boxes a and b geometrically overlap at some t in (0,1): broad-phase
// swept-AABB reject, then continuous x- and y-band intersection. This is the
// ground-truth MAPF-T collision predicate.
inline bool moving_boxes_collide(const BoxMotion& a, const BoxMotion& b) {
    const Rect ra = make_swept_rect(a);
    const Rect rb = make_swept_rect(b);
    if (!rects_overlap(ra, rb)) return false;

    const float d0x = a.x0 - b.x0;
    const float d0y = a.y0 - b.y0;
    const float dvx = (a.x1 - a.x0) - (b.x1 - b.x0);
    const float dvy = (a.y1 - a.y0) - (b.y1 - b.y0);

    float tx0 = 0.0f, tx1 = 1.0f;
    float ty0 = 0.0f, ty1 = 1.0f;
    if (!intersect_open_linear_interval(d0x, dvx, -a.size, b.size, tx0, tx1))
        return false;
    if (!intersect_open_linear_interval(d0y, dvy, -a.size, b.size, ty0, ty1))
        return false;

    return std::max(tx0, ty0) <= std::min(tx1, ty1);
}

}  // namespace Geom
}  // namespace DPFork

#endif  // DPFORK_GEOM_COLLISION_H

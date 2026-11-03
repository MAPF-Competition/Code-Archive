#pragma once
// atlas::box_motion -- a bit-exact, dependency-free mirror of the official
// simulator's swept-box collision primitives (src/ActionModel.cpp anonymous
// namespace). ATLAS's bet is that the planner and executor can share the
// simulator's own action-tube geometry; to reason about that off the
// simulator's hot path we need these primitives without dragging in Grid,
// boost and the whole ActionModel translation unit.
//
// Every float operation below is copied operation-for-operation from
// ActionModel.cpp: the interval maths is not simplified, the subtractions are
// not reordered, std::fabs is not replaced. A different rounding is a different
// verdict at the touching boundary (edge-adjacent boxes, relative velocity
// zero), and that boundary is the exact case ATLAS relies on.
// geom_parity_test.cpp pins this equality against the real primitives over
// millions of inputs; if this drifts, that test fails first and loudly.
#include <algorithm>
#include <cmath>
#include <vector>

namespace atlas {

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

// A flat grid view, not the framework's Grid: atlas must stay free of Grid
// (which pulls in boost::tokenizer and the simulator). `map` is the very
// row-major vector<int> that Grid exposes, so the free-cell test stays
// byte-identical to the official code -- map[loc] != 1 is FREE, 1 == wall,
// as written in src/Grid.cpp (an '@'/'T' cell loads as 1, everything else 0).
struct GridView {
    int rows = 0;
    int cols = 0;
    const std::vector<int>* map = nullptr;
};

inline Rect make_swept_rect(const BoxMotion& m) {
    Rect r;
    r.min_x = std::min(m.x0, m.x1);
    r.min_y = std::min(m.y0, m.y1);
    r.max_x = std::max(m.x0, m.x1) + m.size;
    r.max_y = std::max(m.y0, m.y1) + m.size;
    return r;
}

inline bool rects_overlap(const Rect& a, const Rect& b) {
    return (a.min_x < b.max_x && a.max_x > b.min_x && a.min_y < b.max_y && a.max_y > b.min_y);
}

inline bool motion_swept_bounds_valid(const BoxMotion& m, int rows, int cols) {
    const Rect r = make_swept_rect(m);
    return r.min_x >= 0.0f && r.min_y >= 0.0f &&
           r.max_x <= static_cast<float>(cols) &&
           r.max_y <= static_cast<float>(rows);
}

inline bool intersect_open_linear_interval(float d0, float dv, float lower, float upper, float& out_t0, float& out_t1) {
    const float eps = 1e-6f;
    if (dv > -eps && dv < eps)
    {
        if (d0 > lower + eps && d0 < upper - eps)
        {
            out_t0 = 0.0f;
            out_t1 = 1.0f;
            return true;
        }
        return false;
    }

    float t0 = (lower - d0) / dv;
    float t1 = (upper - d0) / dv;
    if (t0 > t1)
        std::swap(t0, t1);

    const float teps = eps / std::fabs(dv);
    t0 += teps;
    t1 -= teps;

    out_t0 = std::max(0.0f, t0);
    out_t1 = std::min(1.0f, t1);
    return out_t0 <= out_t1;
}

inline bool moving_boxes_collide(const BoxMotion& a, const BoxMotion& b) {
    const Rect ra = make_swept_rect(a);
    const Rect rb = make_swept_rect(b);
    if (!rects_overlap(ra, rb))
        return false;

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

// Mirror of the official motion_hits_hard_obstacle. The simulator takes the
// grid dims as separate ints; here they ride inside the view so a caller cannot
// pass dims that disagree with the map it indexes. loc = r * cols + c and the
// clamps are otherwise identical, so the swept cell range is the same.
inline bool motion_hits_hard_obstacle(const BoxMotion& motion, const GridView& grid) {
    const Rect sweep = make_swept_rect(motion);
    int c0 = std::max(0, static_cast<int>(std::floor(sweep.min_x)));
    int r0 = std::max(0, static_cast<int>(std::floor(sweep.min_y)));
    int c1 = std::min(grid.cols - 1, static_cast<int>(std::ceil(sweep.max_x) - 1));
    int r1 = std::min(grid.rows - 1, static_cast<int>(std::ceil(sweep.max_y) - 1));

    for (int r = r0; r <= r1; r++)
    {
        for (int c = c0; c <= c1; c++)
        {
            const int loc = r * grid.cols + c;
            if ((*grid.map)[loc] != 1)
                continue;

            BoxMotion obstacle;
            obstacle.x0 = obstacle.x1 = static_cast<float>(c);
            obstacle.y0 = obstacle.y1 = static_cast<float>(r);
            obstacle.size = 1.0f;
            if (moving_boxes_collide(motion, obstacle))
                return true;
        }
    }
    return false;
}

}  // namespace atlas

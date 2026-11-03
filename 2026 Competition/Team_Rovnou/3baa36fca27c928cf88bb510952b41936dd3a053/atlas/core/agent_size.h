#pragma once
// atlas::AgentSize -- a validated strong type for the official collision-box side
// length. It closes the reproduced certify() footgun and enforces the
// OFFLINE_RUNTIME section 9 contract that "agent_size is a required geometry
// input" that can never be silently defaulted (A0 blocker B0).
//
// THE FOOTGUN. Every geometry/resolver/certificate entry point used to accept a
// bare `float agent_size = 1.0f`. A caller who wrote certify(gv, prev, req, 5)
// MEANING max_rounds=5 instead bound 5 to agent_size=5.0f, leaving max_rounds at
// its own default 0. On a corridor a size-5 box is out of bounds on every cell,
// so every motion is vetoed and the executor freezes silently, with no error.
// The `= 1.0f` default is the root cause: it let a positional argument slide one
// slot and still compile. AgentSize removes the default AND makes the parameter a
// type no bare numeric literal can fill, so the same mistake now fails to compile.
//
// agent_size is a BOX SIDE LENGTH, not a centre radius: real_position returns the
// box top-left origin (col,row) and the box extends +value to the south-east. The
// protected SharedEnvironment does not publish it; A0 must pin a sanctioned value
// and assert it. This type is the single validated carrier of that value across
// the API boundary. It deliberately does NOT wrap box_motion.h's hot `float size`
// POD field, which is compared millions of times per tick; the strong type lives
// only at the API surface and hands the raw float to the geometry math.
#include <cmath>
#include <stdexcept>

namespace atlas {

// A SANITY envelope, not a sanctioned published bound (the evaluation envelope in
// A0_VERTICAL_SLICE section 2.6 gives no agent_size range). It rejects non-finite,
// non-positive, and obvious unit-error magnitudes while still admitting realistic
// box sides -- including the size-5 value used to reproduce the corridor freeze.
// The largest published map is ~1912 cells on a side, so a box side at or beyond
// this ceiling cannot fit any evaluation map and is a caller error, not a
// geometry input.
inline constexpr float kMinAgentSize = 0.0f;     // exclusive lower bound
inline constexpr float kMaxAgentSize = 1024.0f;  // exclusive sanity ceiling

// Validated box side length, immutable after construction. The only way to obtain
// one is the explicit float constructor, so a value that reached a geometry call
// was validated exactly once, at a named boundary.
class AgentSize {
public:
    // EXPLICIT and float-only. `explicit` blocks the implicit int/double
    // conversions that let a bare literal slip into an agent_size slot; float-only
    // means a braced `AgentSize{1.0}` (double) is a narrowing error, forcing the
    // `1.0f` spelling rather than silently truncating a wider value.
    explicit AgentSize(float side) : value_(side) {
        if (!std::isfinite(side)) {
            throw std::invalid_argument(
                "atlas::AgentSize: side length must be finite");
        }
        if (!(side > kMinAgentSize)) {
            throw std::invalid_argument(
                "atlas::AgentSize: side length must be > 0");
        }
        if (!(side < kMaxAgentSize)) {
            throw std::invalid_argument(
                "atlas::AgentSize: side length exceeds the sanity envelope");
        }
    }

    // No default construction: there is no silent default agent_size anywhere. A
    // caller must name a value, and the type never manufactures 1.0 for them.
    AgentSize() = delete;

    // The float the geometry math multiplies by. Named value(), never an implicit
    // conversion, so a bare AgentSize can never itself slide into a float slot.
    float value() const { return value_; }

private:
    float value_;  // const-after-construction: no setter, single validated write
};

}  // namespace atlas

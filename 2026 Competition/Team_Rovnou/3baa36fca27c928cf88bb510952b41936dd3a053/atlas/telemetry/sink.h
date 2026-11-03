#pragma once
// C2 telemetry core -- the bounded output sink (A0 section 6 "C2";
// OFFLINE_RUNTIME sections 10.1, 10.4). Framework-FREE: stdlib only.
//
// Two hard guarantees this type exists to enforce:
//
//   OFF path      when disabled, emit() is an immediate no-op: it touches neither
//                 the stream nor the heap and never formats anything. A hot loop
//                 that calls a disabled sink pays a single branch, no allocation
//                 and no I/O. (The unit test proves this with an allocation
//                 counter.)
//
//   Bounded ON    when enabled, output is capped at max_lines PER STREAM, so
//                 there is never per-tick console flooding. Detailed records are
//                 meant for a capped harness file, not the console; this sink
//                 caps whatever ostream it is given.
//
// The caller passes an already-bounded C-string line (formatted into a stack
// buffer elsewhere); the sink itself allocates nothing, on or off.
#include <array>
#include <cstddef>
#include <ostream>

#include "telemetry/schema.h"

namespace atlas::telemetry {

class BoundedSink {
public:
    // `out` is borrowed, not owned. When `enabled` is false this is the OFF path.
    // `max_lines` caps emitted lines per stream.
    BoundedSink(std::ostream* out, bool enabled, int max_lines)
        : out_(out), enabled_(enabled), max_lines_(max_lines) {
        emitted_.fill(0);
    }

    bool enabled() const { return enabled_; }

    // Emit one bounded line for `tag`. Disabled => immediate no-op (no stream, no
    // heap, no formatting). Over the per-stream cap => also a no-op. `line` is a
    // caller-owned, already-bounded C-string; the sink copies nothing to the heap.
    void emit(StreamTag tag, const char* line) {
        if (!enabled_) return;  // OFF path: nothing is written or allocated.
        const std::size_t idx = static_cast<std::size_t>(tag);
        if (emitted_[idx] >= max_lines_) return;  // bounded: never per-tick flood.
        ++emitted_[idx];
        // ostream insertion of C-strings does not allocate on the Atlas heap here;
        // it writes into the borrowed stream's own buffer.
        (*out_) << stream_tag_name(tag) << ' ' << line << '\n';
    }

    // How many lines this sink has emitted for a stream (test/telemetry-overhead
    // introspection).
    int emitted_lines(StreamTag tag) const {
        return emitted_[static_cast<std::size_t>(tag)];
    }

private:
    std::ostream* out_;
    bool enabled_;
    int max_lines_;
    std::array<int, kStreamTagCount> emitted_;
};

}  // namespace atlas::telemetry

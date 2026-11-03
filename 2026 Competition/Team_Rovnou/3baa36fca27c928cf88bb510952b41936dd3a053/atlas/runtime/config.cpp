// atlas/runtime/config.cpp -- production, one-time resolution of the immutable
// AtlasConfig plus the single [ATLAS:CONFIG] banner emission (OFFLINE_RUNTIME 9,
// 10.1). Framework-FREE: this translation unit compiles with -I<atlas> only and
// carries no ../inc / boost / legacy dependency.
//
// The resolution logic itself lives in config.h as inline, pure, unit-tested
// functions. What belongs in a .cpp is the process-wide side: resolve the gate
// exactly ONCE, print one banner line (and, on a bad value, one bounded error
// line), and hand every hot-path caller a const reference so it never touches
// getenv again. This is the guard against the 24-thread hot-path getenv that
// once cost 52% on an eval map.
#include "config.h"

#include <iostream>
#include <mutex>

namespace atlas {

namespace {

// Resolve once, emit the banner once, and cache the immutable result. A function
// -local static gives thread-safe one-time initialization without a global
// constructor doing I/O at static-init time.
const ConfigResolution& resolved_once() {
    static const ConfigResolution resolution = [] {
        ConfigResolution r = resolve_config_from_environment();
        std::cerr << config_banner_line(r.config) << '\n';
        if (r.error_line.has_value()) {
            std::cerr << *r.error_line << '\n';
        }
        return r;
    }();
    return resolution;
}

}  // namespace

// The process-wide immutable configuration. Resolved on first use; every later
// call returns the same const object with no environment access.
const AtlasConfig& process_config() { return resolved_once().config; }

// Emit the banner for an arbitrary already-resolved config to a chosen stream,
// for adapters that own their own telemetry sink rather than std::cerr.
void emit_config_banner(std::ostream& out, const AtlasConfig& config) {
    out << config_banner_line(config) << '\n';
}

}  // namespace atlas

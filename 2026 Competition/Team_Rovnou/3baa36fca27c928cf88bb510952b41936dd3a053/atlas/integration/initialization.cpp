// atlas/integration/initialization.cpp -- production helpers for the one-time
// initialization state machine (OFFLINE_RUNTIME 1, 2). Framework-FREE: -I<atlas>
// only, no ../inc / boost / legacy dependency.
//
// The state machine itself is header-inline (initialization.h) so a framework-
// free unit test links against the test translation unit alone. What belongs in
// a .cpp is the map/config fingerprint derivation and the concrete context
// builder: real integration glue that a later node (I1 controller runtime) calls,
// and that unit tests do not need.
#include "initialization.h"

#include <cstdint>
#include <cstring>

namespace atlas {

namespace {

// FNV-1a over the immutable episode inputs. The fingerprint keys the one-time
// build so scheduler/planner and executor initialization converge on the same
// artifact; it is derived from map identity plus the resolved config, never from
// an unavailable simulator seed.
constexpr std::uint64_t kFnvOffset = 1469598103934665603ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

std::uint64_t fnv1a_mix(std::uint64_t hash, std::uint64_t value) {
    for (int byte = 0; byte < 8; ++byte) {
        hash ^= (value >> (byte * 8)) & 0xFFULL;
        hash *= kFnvPrime;
    }
    return hash;
}

}  // namespace

// Derive the map/config fingerprint from plain value inputs. agent_size
// provenance participates so a dev-profile build and a sanctioned build of the
// same map never collide on one cached artifact.
std::uint64_t map_config_fingerprint(int rows, int cols, std::uint64_t map_hash,
                                     const AtlasConfig& config) {
    std::uint64_t hash = kFnvOffset;
    hash = fnv1a_mix(hash, static_cast<std::uint64_t>(static_cast<std::uint32_t>(rows)));
    hash = fnv1a_mix(hash, static_cast<std::uint64_t>(static_cast<std::uint32_t>(cols)));
    hash = fnv1a_mix(hash, map_hash);
    hash = fnv1a_mix(hash,
                     static_cast<std::uint64_t>(static_cast<int>(config.agent_size().source())));
    const std::optional<float> size = config.agent_size().value();
    if (size.has_value()) {
        std::uint32_t bits = 0;
        const float v = *size;
        static_assert(sizeof(bits) == sizeof(v), "float is 32-bit");
        std::memcpy(&bits, &v, sizeof(bits));
        hash = fnv1a_mix(hash, static_cast<std::uint64_t>(bits));
    }
    return hash;
}

// The concrete builder used in production: package the immutable config into the
// complete published handle. Passed to Initializer::initialize as the builder.
ContextHandle build_initialized_context(AtlasConfig config, std::uint64_t fingerprint) {
    return std::make_shared<const InitializedContext>(config, fingerprint);
}

}  // namespace atlas

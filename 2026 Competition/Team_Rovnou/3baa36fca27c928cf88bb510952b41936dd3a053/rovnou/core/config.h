#pragma once
// Backward-compatible thin config used by increment-1 tests. Environment reads
// are centralized in episode_config.h; this wrapper only projects the old names.
#include <cstdlib>

#include "episode_config.h"

namespace rovnou {

struct Config {
    // fast layer: total push work per PIBT root call (0 = unbounded).
    long long pibt_work_limit = 4000;
    // static layer: threads for oracle build.
    int oracle_threads = 4;

    static long long parse_ll(const char* p, long long fallback) {
        if (p == nullptr || *p == '\0') return fallback;
        char* end = nullptr;
        const long long v = std::strtoll(p, &end, 10);
        return (end == p) ? fallback : v;
    }

    static Config from_env() {
        EpisodeConfigInput input;
        const EpisodeConfig episode = EpisodeConfig::resolve(input);
        Config c;
        c.pibt_work_limit = episode.pibt_work_limit;
        c.oracle_threads = episode.oracle_threads;
        return c;
    }
};

}  // namespace rovnou

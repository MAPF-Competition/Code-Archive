#include "log_flags.h"
#include <cstdlib>
#include <cstring>
#include <iostream>

namespace {
    bool read_env(const char* name) {
        const char* v = std::getenv(name);
        return v != nullptr && std::strcmp(v, "1") == 0;
    }
}

namespace LogFlags {
    // C++11 guarantees thread-safe execution of function-scope `static` initializers,
    // so the `read_env` caching below is race-free even if first-touch happens on a
    // worker thread. No mutex cost after initialization; no dynamic allocation.
    bool plan()  { static const bool v = read_env("LORR_LOG_PLAN");  return v; }
    bool tpg()   { static const bool v = read_env("LORR_LOG_TPG");   return v; }
    bool debug() { static const bool v = read_env("LORR_LOG_DEBUG"); return v; }

    void init_and_log() {
        // Force static-cache init by evaluating each flag.
        const bool p = plan();
        const bool t = tpg();
        const bool d = debug();
        // Unconditional self-describing line. Exactly one per process.
        std::cerr << "[LOG-FLAGS] plan=" << (p ? 1 : 0)
                  << " tpg="   << (t ? 1 : 0)
                  << " debug=" << (d ? 1 : 0)
                  << std::endl;
    }
}

#pragma once
// ============================================================================
// TRAFFIC SIGNAL — master gate (LORR_TRAFFIC, three-state, default OFF).
//
// The single on/off switch for the traffic-signal experiment. Today its ONLY
// production consumer is the executor's diagnostic SENSOR (default_executor.cpp
// PASS S): when enabled, the executor measures ACTUAL congestion (held agents /
// failed GOs) into the ExcessPressure field (excess_pressure.h) and logs it.
// Nothing in the planner or scheduler consumes it — it is an OBSERVER, not a
// controller.
//
// History (why it is only a gate now): the first design fed RAW PLANNED
// OCCUPANCY to a scheduler cost and an executor STOP threshold and froze the
// fleet to 0 tasks; the redesign measures actual congestion instead, which
// fixed the freeze, but the scheduler/executor congestion-CONTROL levers were
// neutral/refuted in this repo (memory project_unified_traffic_signal_refuted:
// pickup-cell penalty is structurally inert; executor reorder is the refuted
// -7%..-75% / invalid-action class). So the control knobs were reverted and
// only the safe sensor + field remain, default-OFF, for diagnostics / future
// work. The throughput lever stays GLOBAL STATIC guidance (lanes/cap) + METER.
//
// Gate semantics (the congestion.h / lane_field.h convention): LORR_TRAFFIC
// on/1 forces ON, off/0 forces OFF, unset follows the per-map default
// (map_default_w() > 0 — ships 0 everywhere; not pinned in map_config). The
// [Knobs] banner (TaskScheduler.cpp) prints the EFFECTIVE state.
// R5 (determinism): pure cached env read; no RNG, no clock.
// ============================================================================

#include <cstdlib>
#include <cstring>

namespace DPFork {
namespace TrafficSignal {

// Cached env override (R5: read once per process): unset -> 0, on/1 -> +1,
// off/0 -> -1. The strict token convention shared by every fork gate.
inline int env_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_TRAFFIC");
        if (p == nullptr) return 0;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
        return 0;
    }();
    return v;
}

// Per-map default (set at init from MapConfig if ever pinned; ships 0).
inline int& map_default_w() {
    static int w = 0;
    return w;
}

// THE single gate: env override wins, else the per-map default.
inline bool enabled() {
    const int o = env_override();
    return o != 0 ? (o > 0) : map_default_w() > 0;
}

}  // namespace TrafficSignal
}  // namespace DPFork

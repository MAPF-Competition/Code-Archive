#pragma once
// THE TWO STARVATION LEDGERS, EACH RENDERED AS ONE STRING AND EMITTED WITH ONE fprintf.
// Framework-FREE: stdlib + atlas headers only.
//
// WHY THIS FILE EXISTS -- A RECORD BUILT FROM 16 fprintf CALLS IS NOT A RECORD.
//
// [ATLAS:STARVE_ORIGIN] and [ATLAS:STARVE_OPP] used to be printed like this:
//
//     fprintf(stderr, "[ATLAS:STARVE_ORIGIN] owner=main starved=%lld eq4=%d residue=%lld", ...);
//     for (each bucket) fprintf(stderr, " %s=%lld", name, value);   // 14 more calls
//     fprintf(stderr, "\n");
//
// Each fprintf takes the FILE lock; the LINE does not hold it. MAIN emits these from its tick path
// while the PLANNER thread emits its own heartbeat from controller_plan -- both to stderr, both
// unbuffered -- so the planner's record can land INSIDE main's, between two of those 16 calls. It is
// not a hypothetical: the telemetry-ownership gate caught it on the real bridge TU, in the phase
// where both threads are inside the bridge at once:
//
//   [ATLAS:STARVE_ORIGIN] owner=main starved=0 eq4=1 residue=0 none=0 ... superseded=0[ATLAS:PLAN]
//   owner=planner cycles=960 busy_after_deadline=0 ...
//
// ONE LINE, TWO OWNERS -- exactly the thing this node forbids -- and main's ledger is left truncated
// on the wire, so `unknown=` and the closing bracket of the identity simply are not there for a
// parser to read. eq4/eq5 close INSIDE the binary and are still unreadable in the log, which is the
// worst of both worlds: the identity holds and the evidence cannot show it.
//
// So the record is BUILT FIRST, WHOLE, IN A CALLER-OWNED BUFFER, and then handed to exactly one
// fprintf -- the same discipline m0_line.h and fleet_line.h already keep, and for the same reason.
// A single fprintf of a complete line cannot be interleaved: the FILE lock is held across it.
//
// Truncation is a REFUSAL, not a shorter line: a starvation ledger cut off mid-bucket is a wrong
// ledger, and the caller must say so rather than publish half of it.
#include <cstddef>
#include <cstdio>

#include "exec/execution_runtime.h"  // StarveOrigin / StarveOpportunity + their name functions

namespace atlas::telemetry {

// Enough for the head plus 14 (origin) / 5 (opportunity) `name=value` fields at 64-bit widths.
inline constexpr std::size_t kStarveLineCap = 1024;

// Renders WITHOUT a trailing newline. Returns the characters written, or -1 if the line did not fit.
inline int format_starve_origin_line(char* buf, std::size_t cap, long long starved,
                                     const long long* origin) {
    if (buf == nullptr || cap == 0 || origin == nullptr) return -1;
    long long sum = 0;
    for (std::size_t i = 0; i < static_cast<std::size_t>(StarveOrigin::kCount); ++i) {
        sum += origin[i];
    }
    int n = std::snprintf(buf, cap,
                          "[ATLAS:STARVE_ORIGIN] owner=main starved=%lld eq4=%d residue=%lld",
                          starved, (sum == starved) ? 1 : 0, starved - sum);
    if (n < 0 || static_cast<std::size_t>(n) >= cap) return -1;
    for (std::size_t i = 0; i < static_cast<std::size_t>(StarveOrigin::kCount); ++i) {
        const int w = std::snprintf(buf + n, cap - static_cast<std::size_t>(n), " %s=%lld",
                                    starve_origin_name(static_cast<StarveOrigin>(i)), origin[i]);
        if (w < 0 || static_cast<std::size_t>(n + w) >= cap) return -1;
        n += w;
    }
    return n;
}

inline int format_starve_opp_line(char* buf, std::size_t cap, bool probe_on, long long starved,
                                  const long long* opportunity) {
    if (buf == nullptr || cap == 0 || opportunity == nullptr) return -1;
    long long sum = 0;
    for (std::size_t i = 0; i < static_cast<std::size_t>(StarveOpportunity::kCount); ++i) {
        sum += opportunity[i];
    }
    int n = std::snprintf(
        buf, cap, "[ATLAS:STARVE_OPP] owner=main probe=%d starved=%lld eq5=%d residue=%lld",
        probe_on ? 1 : 0, starved, (sum == starved) ? 1 : 0, starved - sum);
    if (n < 0 || static_cast<std::size_t>(n) >= cap) return -1;
    for (std::size_t i = 0; i < static_cast<std::size_t>(StarveOpportunity::kCount); ++i) {
        const int w = std::snprintf(
            buf + n, cap - static_cast<std::size_t>(n), " %s=%lld",
            starve_opportunity_name(static_cast<StarveOpportunity>(i)), opportunity[i]);
        if (w < 0 || static_cast<std::size_t>(n + w) >= cap) return -1;
        n += w;
    }
    return n;
}

}  // namespace atlas::telemetry

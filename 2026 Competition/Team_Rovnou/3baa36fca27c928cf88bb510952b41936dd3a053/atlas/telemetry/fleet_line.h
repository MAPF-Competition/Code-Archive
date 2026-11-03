#pragma once
// THE FLEET LIVENESS LINE. Framework-FREE: stdlib + atlas headers only.
//
// WHY IT CARRIES INTEGERS NOW. L0b-3b changed the bool this gate is built from: `moving = committed
// || (go && !queue_empty)` -- what the executor INTENDED -- became `commanded_motion = GO &&
// motion_front`. Every past GATE_starved and GATE_no_progress value is therefore superseded, and the
// change had to be visible.
//
// IT WAS NOT. The line printed `moving=%.3f` and nothing else, so I read "= 81382 ticks" back out of
// it by multiplying the rounded share by errand_ticks. On maze the counts differ by about 30 in
// 107,934: three decimals cannot see that, and neither could I. That is the divide-two-averages
// error RULES.md section 13 forbids, committed by the person who had spent the day pointing it out
// -- and it is the same defect the M0 line had until it started printing `<class>_n`.
//
// So the counts print, and they must CLOSE. A robot-tick is delayed, or idle, or it holds an errand;
// and an errand-tick is moving, starved, blocked by the CERTIFICATE, or blocked by the ORDER. Those
// last two are DISJOINT in FleetUtilization::tick (an if/else-if chain), and they are different
// defects with different owners -- the certificate is geometry's, the order is the temporal plan's --
// so the line names them apart: `blocked_cert_n` and `blocked_order_n`, matching the `blocked_cert`
// and `blocked_order` shares it has always printed. A fleet ledger whose parts do not sum to its
// whole is not a ledger, and a reader can now check that instead of trusting it.
//
// THE SHARES ARE BYTE-UNCHANGED. Every committed evidence row and every parser reads them.
//
// AND `commanded_motion` IS NOT `executed_motion`. This gate asks what the EXECUTOR did with what it
// knew, on the tick it knew it -- a same-tick liveness alarm. Whether the fleet actually MOVED is
// M0's question, and RULES.md section 7 says only the next protected observation may answer it. One
// bool cannot honestly answer both, and for the whole campaign one bool was asked to.
#include <cstddef>
#include <cstdio>

#include "exec/fleet_utilization.h"

namespace atlas {

// Renders the line into `buf` WITHOUT a trailing newline. Returns the characters written, or -1 if
// it did not fit -- a truncated ledger line is not a short one, it is a wrong one.
inline int format_fleet_line(char* buf, std::size_t cap, const FleetUtilization& f,
                             const FleetGateBars& bars) {
    if (buf == nullptr || cap == 0) return -1;

    const long long errand = f.errand_ticks();
    const auto share_of_errand = [errand](long long n) -> double {
        return errand > 0 ? static_cast<double>(n) / static_cast<double>(errand) : 0.0;
    };

    // owner=main. EVERY number on this line is now MAIN's. It was not: no_progress_max /
    // GATE_no_progress came from sample_no_progress(), which the PLANNER called -- so it WROTE
    // no_progress_share_max_ while reading MAIN's live ticks_since_motion_[]. One line carried a
    // gate from each thread. sample_no_progress() is called by MAIN now (framework_bridge_entry.cpp,
    // controller_next_command), which is what lets this line state a single owner and mean it.
    const int written = std::snprintf(
        buf, cap,
        "[ATLAS:FLEET] owner=main errand_ticks=%lld moving=%.3f blocked_cert=%.3f "
        "blocked_order=%.3f "
        "starved=%.3f no_progress_max=%.3f delayed_ticks=%lld idle_ticks=%lld "
        "GATE_starved(<=%.2f)=%s GATE_no_progress(<=%.2f)=%s "
        "errand_n=%lld moving_n=%lld starved_n=%lld blocked_cert_n=%lld blocked_order_n=%lld "
        "delayed_n=%lld idle_n=%lld",
        errand, f.moving_share(), share_of_errand(f.blocked_ticks()),
        share_of_errand(f.blocked_by_order_ticks()), f.starved_share(),
        f.no_progress_share_max(), f.delayed_ticks(), f.idle_ticks(),
        bars.max_starved_share, f.starvation_gate_passes(bars) ? "PASS" : "FAIL",
        bars.max_no_progress_share, f.no_progress_gate_passes(bars) ? "PASS" : "FAIL",
        errand, f.moving_ticks(), f.starved_ticks(), f.blocked_ticks(),
        f.blocked_by_order_ticks(), f.delayed_ticks(), f.idle_ticks());

    if (written < 0 || static_cast<std::size_t>(written) >= cap) return -1;
    return written;
}

}  // namespace atlas

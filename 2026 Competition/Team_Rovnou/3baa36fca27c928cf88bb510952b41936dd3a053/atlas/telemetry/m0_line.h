#pragma once
// THE M0 SUMMARY LINE. Framework-FREE: stdlib + atlas headers only.
//
// WHY THE LINE IS A UNIT AND NOT AN fprintf. Everything M0 has ever been read through was a
// `std::fprintf` buried in the framework bridge, so the only way to know what it said was to run
// the binary and look at a log. Nothing could assert it, so nothing did -- and a window-288
// heartbeat was filed as an episode total in every evidence row this campaign has. A line that
// carries a verdict has to be produced by something a test can call.
//
// WHAT IT CARRIES, AND WHY EACH PART IS THERE:
//
//   owner=main               WHO OWNS EVERY NUMBER ON THIS LINE. b.m0 is written by MAIN, inside
//                            controller_next_command, on every robot-tick. It is therefore emitted
//                            by MAIN, and a reader can see that without opening the bridge. A record
//                            whose owner is not stated cannot be checked for mixing.
//
//   summary=final|heartbeat  This block is emitted on MAIN's tick cadence AND once at process exit.
//                            For the whole campaign the two were indistinguishable, so the reader
//                            found the end of a run with `tail -1`. It isn't one. The line says.
//
//                            AND THE TAG IS `[ATLAS:M0]` FOR BOTH, ON PURPOSE. It briefly was not:
//                            the final line was tagged `[ATLAS:M0:FINAL]`, which reads as an
//                            improvement and is a trap. `atlas/tools/sweep.sh` greps the EXACT
//                            literal `\[ATLAS:M0\]` and takes `tail -1` -- and that literal CANNOT
//                            match `[ATLAS:M0:FINAL]`. So the final line existed, closed, and was
//                            invisible to the reader that produced every evidence row: sweep.sh
//                            went on returning the window-288 heartbeat. A fix a reader cannot see
//                            is not a fix. One token, and the last line in the log is the one that
//                            counted to the last tick, whichever way it is grepped. WHICH summary
//                            it is stays stated -- in `summary=`, where a parser can read it
//                            (tick_ledger.py does, and refuses a log with != 1 final).
//
//   ticks/expected/residue/closes
//                            The coverage gate, ON the line, so no reader recomputes it. `ticks` is
//                            what M0 counted; `expected` is the fleet-episode the SIMULATOR's own
//                            clock reported; `closes` is both halves of the contract. `exclusive`
//                            stays and stays half: it only ever asked whether the ticks M0 counted
//                            were filed, never whether it counted them all.
//
//   <class>=%.4f             The actionable shares, BYTE-UNCHANGED. m0cut_v2, m0_starve and every
//                            sweep.sh gate read these; this file adds, it does not rename.
//
//   <class>_n=%lld           The integer counts, and they sum to `ticks`. A COUNT CANNOT BE
//                            RECOVERED FROM A SHARE: `actionable_share` is count/(total-delayed) at
//                            four decimals, while the common ledger's denominator is agents*ticks.
//                            The one time the two were compared, `delay` "matched to 0.01pt" -- and
//                            it matched because delay is 1.5% of the episode, not because the
//                            quantities were the same thing. Reconstructing an integer from a
//                            rounded ratio is the divide-two-averages error RULES.md section 13
//                            forbids. A zero-tolerance reconciliation needs the integers.
#include <cstddef>
#include <cstdio>

#include "core/loss_class.h"

namespace atlas {

// Renders the line into `buf` WITHOUT a trailing newline (the caller owns the line ending).
// Returns the number of characters written, or -1 if it did not fit -- a truncated ledger line is
// not a short ledger line, it is a wrong one, and it must fail rather than be published.
inline int format_m0_line(char* buf, std::size_t cap, const M0Ledger& m0, bool is_final) {
    if (buf == nullptr || cap == 0) return -1;

    std::size_t off = 0;
    const auto put = [&](int written) -> bool {
        if (written < 0 || static_cast<std::size_t>(written) >= cap - off) return false;
        off += static_cast<std::size_t>(written);
        return true;
    };

    if (!put(std::snprintf(
            buf + off, cap - off,
            "[ATLAS:M0] owner=main summary=%s ticks=%lld expected=%lld unobserved_final=%lld "
            "residue=%lld closes=%d exclusive=%d",
            is_final ? "final" : "heartbeat", m0.total(), m0.expected_ticks(),
            m0.unobserved_final(), m0.residue(), m0.closes() ? 1 : 0, m0.exclusive() ? 1 : 0))) {
        return -1;
    }

    for (int i = 0; i < static_cast<int>(LossClass::kCount); ++i) {
        const LossClass c = static_cast<LossClass>(i);
        if (!put(std::snprintf(buf + off, cap - off, " %s=%.4f", loss_class_name(c),
                               m0.actionable_share(c)))) {
            return -1;
        }
    }
    for (int i = 0; i < static_cast<int>(LossClass::kCount); ++i) {
        const LossClass c = static_cast<LossClass>(i);
        if (!put(std::snprintf(buf + off, cap - off, " %s_n=%lld", loss_class_name(c),
                               m0.count(c)))) {
            return -1;
        }
    }
    return static_cast<int>(off);
}

}  // namespace atlas

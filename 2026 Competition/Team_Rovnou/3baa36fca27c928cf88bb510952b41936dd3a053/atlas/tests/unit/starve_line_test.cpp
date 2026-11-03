// THE STARVATION LEDGERS MUST SURVIVE THE WIRE. Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS FILE PINS, MEASURED ON THE REAL BRIDGE. Both records used to be printed with 16
// separate fprintf calls -- a head, one per bucket, then "\n" -- and stdio takes the FILE lock per
// CALL, not per LINE. MAIN emits them from its tick path; the PLANNER emits its own heartbeat from
// controller_plan; both go to unbuffered stderr. The telemetry-ownership gate caught the result on
// the production translation unit:
//
//   [ATLAS:STARVE_ORIGIN] owner=main starved=0 eq4=1 residue=0 none=0 ... superseded=0[ATLAS:PLAN]
//   owner=planner cycles=960 busy_after_deadline=0 ...
//
// The planner's ENTIRE record landed inside main's, mid-bucket. One line, two owners -- and main's
// ledger truncated on the wire, so a parser cannot even read the identity that closed correctly
// inside the binary.
//
// WHAT IS PINNED HERE:
//   1. each ledger renders as ONE complete string (the caller emits it with ONE fprintf, which
//      stdio cannot interleave);
//   2. the identity is computed by the renderer from the buckets it is about to print -- eq4/eq5 and
//      the residue describe THE NUMBERS ON THE LINE, not some other instant;
//   3. every bucket is named on the line (a ledger missing a class is a ledger that closes by
//      losing);
//   4. a line that does not fit REFUSES (-1) rather than emitting a truncated ledger.
#include <cstdio>
#include <cstring>
#include <string>

#include "telemetry/starve_line.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::StarveOpportunity;
using atlas::StarveOrigin;
using atlas::telemetry::format_starve_opp_line;
using atlas::telemetry::format_starve_origin_line;
using atlas::telemetry::kStarveLineCap;

constexpr std::size_t kOriginCount = static_cast<std::size_t>(StarveOrigin::kCount);
constexpr std::size_t kOppCount = static_cast<std::size_t>(StarveOpportunity::kCount);

void test_origin_renders_one_whole_line_that_closes() {
    long long origin[kOriginCount] = {0};
    origin[static_cast<std::size_t>(StarveOrigin::kCutToZero)] = 7;
    origin[static_cast<std::size_t>(StarveOrigin::kNoPrefix)] = 5;

    char buf[kStarveLineCap];
    const int n = format_starve_origin_line(buf, sizeof(buf), /*starved=*/12, origin);
    check(n > 0, "the line renders");
    const std::string s(buf);

    check(static_cast<int>(s.size()) == n, "the returned length IS the string -- one whole record");
    check(s.find('\n') == std::string::npos,
          "and it carries NO newline: the caller adds exactly one, with exactly one fprintf, so "
          "stdio cannot splice another thread's record into the middle of this one");
    check(s.rfind("[ATLAS:STARVE_ORIGIN] owner=main ", 0) == 0, "tagged, and owned by main");
    check(s.find(" eq4=1") != std::string::npos && s.find(" residue=0") != std::string::npos,
          "the identity CLOSES against the buckets on this same line (7 + 5 == 12)");
    check(s.find(" cut_to_zero=7") != std::string::npos && s.find(" no_prefix=5") != std::string::npos,
          "the two nonzero causes are named with their integer counts");

    // EVERY class is on the line. A ledger that prints only the nonzero buckets can close while
    // hiding the one that would have explained the gap.
    for (std::size_t i = 0; i < kOriginCount; ++i) {
        const std::string key =
            std::string(" ") + atlas::starve_origin_name(static_cast<StarveOrigin>(i)) + "=";
        check(s.find(key) != std::string::npos, "every origin class is named on the line");
    }
}

void test_origin_states_a_broken_identity_instead_of_hiding_it() {
    long long origin[kOriginCount] = {0};
    origin[static_cast<std::size_t>(StarveOrigin::kSuperseded)] = 3;

    char buf[kStarveLineCap];
    check(format_starve_origin_line(buf, sizeof(buf), /*starved=*/10, origin) > 0, "renders");
    const std::string s(buf);
    check(s.find(" eq4=0") != std::string::npos,
          "10 starved ticks against 3 attributed do NOT close, and the line SAYS eq4=0 rather than "
          "clamping the residue away");
    check(s.find(" residue=7") != std::string::npos,
          "and it prints the residue -- the exact number of robot-ticks nothing explains");
}

void test_opportunity_renders_one_whole_line_and_keeps_the_probe_flag() {
    long long opp[kOppCount] = {0};
    opp[static_cast<std::size_t>(StarveOpportunity::kRetainedFrontWouldGo)] = 4;
    opp[static_cast<std::size_t>(StarveOpportunity::kBlockedByOrder)] = 2;

    char buf[kStarveLineCap];
    const int n = format_starve_opp_line(buf, sizeof(buf), /*probe_on=*/true, /*starved=*/6, opp);
    check(n > 0, "the line renders");
    const std::string s(buf);
    check(s.find('\n') == std::string::npos, "one whole record, no embedded newline");
    check(s.rfind("[ATLAS:STARVE_OPP] owner=main ", 0) == 0, "tagged, and owned by main");
    check(s.find(" probe=1") != std::string::npos,
          "probe=1 -- a zero here with the probe OFF is NOTHING, not a null, and the flag is what "
          "lets a reader tell the two apart");
    check(s.find(" eq5=1") != std::string::npos && s.find(" residue=0") != std::string::npos,
          "the identity closes against the buckets on this line (4 + 2 == 6)");
    check(s.find(" would_go=4") != std::string::npos, "the recoverable headroom is named");

    char off[kStarveLineCap];
    check(format_starve_opp_line(off, sizeof(off), /*probe_on=*/false, 6, opp) > 0, "renders");
    check(std::string(off).find(" probe=0") != std::string::npos, "and probe=0 when it never ran");
}

void test_a_line_that_does_not_fit_refuses() {
    long long origin[kOriginCount] = {0};
    origin[0] = 1;
    char tiny[40];
    check(format_starve_origin_line(tiny, sizeof(tiny), 1, origin) == -1,
          "a ledger that does not fit REFUSES -- a truncated starvation ledger is not a shorter "
          "ledger, it is a wrong one, and publishing half of it is how a broken decomposition "
          "survives");

    long long opp[kOppCount] = {0};
    check(format_starve_opp_line(tiny, sizeof(tiny), true, 1, opp) == -1, "and so does the other");
    check(format_starve_origin_line(nullptr, 100, 1, origin) == -1, "a null buffer refuses");
    check(format_starve_origin_line(tiny, 0, 1, origin) == -1, "a zero capacity refuses");
}

}  // namespace

int main() {
    test_origin_renders_one_whole_line_that_closes();
    test_origin_states_a_broken_identity_instead_of_hiding_it();
    test_opportunity_renders_one_whole_line_and_keeps_the_probe_flag();
    test_a_line_that_does_not_fit_refuses();

    if (failures != 0) {
        std::printf("starve_line_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("starve_line_test: OK\n");
    return 0;
}

// L0b-2a RED -- THE M0 LINE IS THE CONTRACT, SO THE LINE IS WHAT GETS TESTED.
// Framework-FREE: stdlib + atlas headers only.
//
// WHY THE FORMATTING MOVES OUT OF THE BRIDGE. Everything M0 has ever been read through is a
// `std::fprintf` buried in framework_bridge_entry.cpp, so the only way to check what it says has
// been to run the binary and look at a log. That is how a window-288 heartbeat was filed as an
// episode total in every evidence row this campaign has: nothing could assert the line, so nobody
// did. A line that carries a verdict must be produced by something a test can call.
//
// WHY INTEGER COUNTS. M0 prints `actionable_share(c)` as `%.4f` -- a share, rounded, over a
// denominator (`total - delayed`) that is NOT the common ledger's denominator (`agents x ticks`).
// The one time those two were compared, `delay` "matched to 0.01pt" and the match was an accident
// of delay being 1.5%: two different quantities agreeing because both were small. RULES.md section
// 13 already forbids deriving a metric by dividing two averages, and reconstructing a COUNT from a
// rounded SHARE is exactly that. A zero-tolerance reconciliation needs the integers themselves.
//
// So the line must carry, per class, `<class>_n=<integer>`, and the ten of them must sum to
// `ticks`. The shares stay, unchanged, so no existing parser breaks.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "core/loss_class.h"
#include "telemetry/m0_line.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::LossClass;
using atlas::M0Ledger;
using atlas::PlanDisposition;
using atlas::TickFacts;

TickFacts fact(PlanDisposition d, bool executed, bool forward, bool delayed) {
    TickFacts f;
    f.disposition = d;
    f.queue_empty = false;
    f.executed = executed;
    f.executed_forward = forward;
    f.delayed = delayed;
    return f;
}

// A ledger with every class populated, so a missing field cannot hide behind a zero.
M0Ledger populated(long long expected) {
    M0Ledger led;
    for (int i = 0; i < 11; ++i) led.add(fact(PlanDisposition::kPlanned, true, true, false));
    for (int i = 0; i < 7; ++i) led.add(fact(PlanDisposition::kPlanned, true, false, false));
    for (int i = 0; i < 5; ++i) led.add(fact(PlanDisposition::kPlanned, false, false, true));
    for (int i = 0; i < 3; ++i) led.add(fact(PlanDisposition::kNoErrand, false, false, false));
    for (int i = 0; i < 2; ++i) led.add(fact(PlanDisposition::kNoRoute, false, false, false));
    for (int i = 0; i < 4; ++i) led.add(fact(PlanDisposition::kHeld, false, false, false));
    for (int i = 0; i < 6; ++i) led.add(fact(PlanDisposition::kAtErrand, false, false, false));
    for (int i = 0; i < 8; ++i) {
        TickFacts f = fact(PlanDisposition::kPlanned, false, false, false);
        f.queue_empty = true;                                   // starved
        led.add(f);
    }
    for (int i = 0; i < 9; ++i) {
        TickFacts f = fact(PlanDisposition::kPlanned, false, false, false);
        f.stopped_by_order = true;                              // stopped_order
        led.add(f);
    }
    for (int i = 0; i < 10; ++i) {
        led.add(fact(PlanDisposition::kPlanned, false, false, false));  // stopped_cert
    }
    led.expect(expected);
    return led;
}

std::string render(const M0Ledger& led, bool is_final) {
    char buf[2048];
    const int written = atlas::format_m0_line(buf, sizeof(buf), led, is_final);
    check(written > 0, "the line must fit its buffer and report how much it wrote");
    check(written == static_cast<int>(std::strlen(buf)), "the return is the length it wrote");
    check(std::strchr(buf, '\n') == nullptr,
          "the line carries no newline of its own -- the caller owns the line ending");
    return std::string(buf);
}

// Pull `key=<integer>` out of the line. -1 if absent. Deliberately reads the LINE, not the ledger:
// the line is what evidence is made of, and an accessor that agrees with itself proves nothing.
long long field(const std::string& s, const char* key) {
    const std::string k = std::string(" ") + key + "=";
    const std::size_t at = s.find(k);
    if (at == std::string::npos) return -1;
    return std::strtoll(s.c_str() + at + k.size(), nullptr, 10);
}

bool has(const std::string& s, const std::string& what) {
    return s.find(what) != std::string::npos;
}

// 1: THE LINE SAYS WHICH SUMMARY IT IS. A reader must never locate the end of a run by position.
void test_the_line_names_itself() {
    const M0Ledger led = populated(75);

    const std::string fin = render(led, /*is_final=*/true);
    check(fin.rfind("[ATLAS:M0] owner=main summary=final ", 0) == 0,
          "the FINAL summary announces itself IN A FIELD -- `tail -1` is not a way of finding the "
          "end of a run, and using it as one filed a window-288 heartbeat as an episode total in "
          "every evidence row this campaign has");

    // AND IT DOES IT UNDER THE SAME TAG AS THE HEARTBEAT, DELIBERATELY. A `[ATLAS:M0:FINAL]` tag
    // reads as an improvement and is a trap: sweep.sh greps the exact literal `\[ATLAS:M0\]` and
    // `tail -1`, which cannot match it -- so the closing line was invisible to the only reader that
    // produced evidence, and the 95.67% heartbeat kept being filed as the episode. The tag is what
    // a grep finds; `summary=` is what a parser reads. Both must land on the same line.
    check(fin.find("[ATLAS:M0:FINAL]") == std::string::npos,
          "the final line must be findable by the literal every reader already greps -- a tag only "
          "the fix knows about is a fix nobody gets");

    const std::string beat = render(led, /*is_final=*/false);
    check(beat.rfind("[ATLAS:M0] owner=main summary=heartbeat ", 0) == 0,
          "and a heartbeat says so too, so silence is never mistaken for finality");

    // WHOSE NUMBERS THESE ARE, ON THE LINE. b.m0 is written by MAIN on every robot-tick; a record
    // that does not name its owner cannot be checked for carrying two.
    check(fin.find(" owner=main ") != std::string::npos &&
              beat.find(" owner=main ") != std::string::npos,
          "both summaries name their owner");
}

// 2: THE COVERAGE GATE TRAVELS ON THE LINE, not in the reader's head.
void test_the_line_carries_the_gate() {
    const M0Ledger led = populated(75);   // 65 ticks counted against a 75-tick expectation
    const std::string s = render(led, true);

    check(field(s, "ticks") == led.total(), "ticks");
    check(field(s, "expected") == 75, "the fleet-episode the simulator reported");
    check(field(s, "unobserved_final") == 0,
          "THE TICKS NO OBSERVATION COULD JUDGE, on the line. A deferred ledger classifies tick t "
          "from the observation at t+1, so the LAST tick has none -- and it is STATED at exactly n "
          "rather than shrinking `expected` to n*(T-1), which would make it vanish");
    check(field(s, "residue") == 75 - led.total(), "and the arithmetic, so nobody redoes it");
    check(field(s, "closes") == 0,
          "THE GATE, ON THE LINE: this ledger did not count 10 of the 75 robot-ticks, and it says "
          "so -- rather than printing exclusive=1 and leaving a reader to notice");
    check(field(s, "exclusive") == 1,
          "while exclusive stays TRUE, which is the whole point: it only ever asked whether the "
          "ticks it counted were filed, never whether it counted them all");
}

// 3: TEN INTEGER COUNTS, AND THEY SUM TO ticks. This is the zero-tolerance reconciliation's
//    only honest input.
void test_every_class_carries_an_integer_count_and_they_close() {
    const M0Ledger led = populated(75);
    const std::string s = render(led, true);

    long long sum = 0;
    for (int i = 0; i < static_cast<int>(LossClass::kCount); ++i) {
        const LossClass c = static_cast<LossClass>(i);
        const std::string key = std::string(atlas::loss_class_name(c)) + "_n";
        const long long v = field(s, key.c_str());
        check(v >= 0, (std::string("class ") + key + " must appear on the line as an INTEGER: a "
                       "count cannot be recovered from a rounded share, and pretending otherwise "
                       "is the divide-two-averages error RULES.md section 13 forbids").c_str());
        check(v == led.count(c), (key + " must be the ledger's own count").c_str());
        sum += v;
    }
    check(sum == field(s, "ticks"),
          "SUM OF THE TEN COUNTS == ticks. If the printed counts do not close, the printed shares "
          "describe nothing, whatever exclusive() says about the struct they came from");
}

// 4: THE EXISTING SHARE FIELDS ARE UNTOUCHED. Every committed evidence row and every parser in
//    the repository reads them; this node adds, it does not rename.
void test_the_share_fields_are_unchanged() {
    const M0Ledger led = populated(75);
    const std::string s = render(led, true);

    for (int i = 0; i < static_cast<int>(LossClass::kCount); ++i) {
        const LossClass c = static_cast<LossClass>(i);
        char want[64];
        std::snprintf(want, sizeof(want), " %s=%.4f", atlas::loss_class_name(c),
                      led.actionable_share(c));
        check(has(s, want),
              (std::string("the actionable share for ") + atlas::loss_class_name(c) +
               " must still print, byte for byte -- m0cut_v2, m0_starve and every sweep.sh gate "
               "read these").c_str());
    }
}

}  // namespace

int main() {
    test_the_line_names_itself();
    test_the_line_carries_the_gate();
    test_every_class_carries_an_integer_count_and_they_close();
    test_the_share_fields_are_unchanged();

    if (failures != 0) {
        std::printf("m0_line_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("m0_line_test: OK\n");
    return 0;
}

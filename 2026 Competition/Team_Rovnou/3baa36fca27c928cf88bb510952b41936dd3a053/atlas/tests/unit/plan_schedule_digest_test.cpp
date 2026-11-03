// P10c RED -- THE IDENTITY MUST AUTHENTICATE THE SCHEDULE, NOT JUST THE MOTIONS.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS (owner review of P10c). The public Plan now carries the planner's
// SCHEDULE -- its waits included, at their true slots -- because that is the order the
// executor builds its TPG from. But the identity digest was still fingerprinting the
// MOTIONS. Two generations with the same motions and DIFFERENT wait placement therefore
// produced the SAME digest, and the identity check that is supposed to guarantee "the
// Plan the framework handed back is the Plan we published" would have waved through a
// plan whose ORDER was completely different from the one we solved.
//
// A digest that cannot see the waits cannot authenticate a plan whose meaning lives in
// them.
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/plan_generation.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

}  // namespace

int main() {
    using atlas::Act;

    // Same motions. Different WAIT PLACEMENT -- so a different plan, and a different order.
    const std::vector<std::vector<Act>> a = {{Act::W, Act::FW}, {Act::FW}};
    const std::vector<std::vector<Act>> b = {{Act::FW, Act::W}, {Act::FW}};
    const std::vector<std::vector<Act>> motions_only_a = {{Act::FW}, {Act::FW}};
    const std::vector<std::vector<Act>> motions_only_b = {{Act::FW}, {Act::FW}};

    check(motions_only_a == motions_only_b,
          "the two plans are INDISTINGUISHABLE once the waits are stripped -- which is "
          "exactly why the digest must not strip them");

    const std::uint64_t da = atlas::plan_public_digest(7, a);
    const std::uint64_t db = atlas::plan_public_digest(7, b);
    check(da != db,
          "W PLACEMENT CHANGES THE DIGEST: a plan whose order differs has a different "
          "identity");

    // And the ordinary guarantees still hold.
    check(atlas::plan_public_digest(7, a) == da, "the digest is stable");
    check(atlas::plan_public_digest(8, a) != da, "the generation id is authenticated");
    const std::vector<std::vector<Act>> shifted = {{Act::FW}, {Act::W, Act::FW}};
    check(atlas::plan_public_digest(7, shifted) != da,
          "moving a wait to a DIFFERENT ROBOT changes the identity too");
    check(atlas::plan_public_digest(7, {}) != da, "an empty plan is not this plan");

    if (failures != 0) {
        std::printf("plan_schedule_digest_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("plan_schedule_digest_test: OK\n");
    return 0;
}

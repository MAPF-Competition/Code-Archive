// NODE G1 -- the AgentSize strong type closes the reproduced certify() footgun.
//
// This is a framework-free unit test (stdlib + atlas headers under -I<atlas>
// only). It proves three things:
//
//   1. AgentSize validates its input and cannot be default-constructed or
//      implicitly built from a bare numeric literal.
//   2. RUNTIME: on a 1x5 corridor with three east-facing FW agents, a size-5 box
//      is out of bounds everywhere and freezes the whole fleet, while size 1.0
//      lets the train advance. This is the geometry the footgun weaponized -- the
//      value that used to arrive silently when a caller wrote certify(...,5)
//      meaning max_rounds.
//   3. COMPILE FAILURE (the real proof of "closed"): the two footgun spellings
//      -- resolve(grid,prev,req) with three args, and certify(grid,prev,req,5)
//      with a bare int in the agent_size slot -- no longer compile. The guard
//      shells out to g++ with the unit flags and asserts a NON-ZERO exit, and a
//      positive control confirms the correct AgentSize forms still compile.
//
// RED baseline (captured against the pre-refactor code, before AgentSize existed):
//   * runtime footgun: certify(gv,prev,req,5) -> GO=0 (frozen, 5 bound to
//     agent_size=5.0f), certify(gv,prev,req,1.0f,5) -> GO=3. Footgun reproduced.
//   * compile guard: both negative snippets compiled with EXIT 0 (the `=1.0f`
//     default let the 3-arg call and the bare-int call slide through), so the
//     guard's check(exit != 0) aborted -- i.e. this test was RED.
// After the refactor both snippets fail to compile and the guard passes GREEN.
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <string>
#include <sys/wait.h>
#include <type_traits>
#include <vector>

#include "core/agent_size.h"
#include "exec/certificate.h"

namespace {

int g_checks = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "agent_size: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

// --- compile-time contract: no default, no implicit numeric conversion --------
static_assert(!std::is_default_constructible<atlas::AgentSize>::value,
              "AgentSize must not be default-constructible");
static_assert(std::is_constructible<atlas::AgentSize, float>::value,
              "AgentSize is explicitly constructible from float");
static_assert(!std::is_convertible<float, atlas::AgentSize>::value,
              "AgentSize(float) must be explicit -- no implicit float conversion");
static_assert(!std::is_convertible<int, atlas::AgentSize>::value,
              "no implicit int -> AgentSize conversion");
static_assert(!std::is_convertible<double, atlas::AgentSize>::value,
              "no implicit double -> AgentSize conversion");

// --- runtime validation of the strong type ------------------------------------
void agent_size_validates_its_input() {
    check(atlas::AgentSize{1.0f}.value() == 1.0f, "1.0 is a valid side length");
    check(atlas::AgentSize{0.5f}.value() == 0.5f, "0.5 is a valid side length");
    // The footgun MAGNITUDE is a constructible value; the type does not reject it,
    // it only forces the caller to spell it out (AgentSize{5.0f}) rather than let
    // a bare 5 slide into the agent_size slot.
    check(atlas::AgentSize{5.0f}.value() == 5.0f, "5.0 is a constructible side");

    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    struct { float side; const char* why; } bad[] = {
        {0.0f, "zero"},   {-1.0f, "negative"}, {inf, "infinite"},
        {nan, "NaN"},     {1.0e9f, "absurd"},
    };
    for (const auto& b : bad) {
        bool threw = false;
        try {
            atlas::AgentSize{b.side};
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        check(threw, b.why);
    }
}

// --- runtime: the corridor the footgun froze ----------------------------------
atlas::TubeState east_fw(int loc) {
    atlas::TubeState s;
    s.location = loc;
    s.orientation = 0;  // east
    s.counter_max = 3;
    s.counter_count = 0;
    s.current_action = atlas::Act::NA;
    return s;
}

int go_count(const atlas::Certificate& c) {
    int go = 0;
    for (atlas::Act a : c.certified)
        if (a == atlas::Act::FW) ++go;
    return go;
}

void corridor_footgun_value_freezes_but_only_when_spelled_out() {
    const std::vector<int> map = {0, 0, 0, 0, 0};  // 1x5 corridor, all free
    atlas::GridView grid{1, 5, &map};
    const std::vector<atlas::AgentState> prev = {east_fw(0), east_fw(1), east_fw(2)};
    const std::vector<atlas::Act> req(3, atlas::Act::FW);

    // The footgun value (5) now has to be an explicit AgentSize. A size-5 box is
    // out of bounds on every corridor cell, so every FW is vetoed and the fleet
    // freezes -- the exact silent failure a bare certify(...,5) used to cause.
    const atlas::Certificate frozen =
        atlas::certify(grid, prev, req, atlas::AgentSize{5.0f}, 5);
    check(go_count(frozen) == 0, "size-5 box freezes all three corridor agents");

    // The intended geometry (1.0) with max_rounds=5 advances the whole train.
    const atlas::Certificate moving =
        atlas::certify(grid, prev, req, atlas::AgentSize{1.0f}, 5);
    check(go_count(moving) == 3, "size-1 box lets the corridor train advance");

    std::printf("corridor: size5 GO=%d (frozen)  size1 GO=%d (advancing)\n",
                go_count(frozen), go_count(moving));
}

// --- compile-failure guard: the real proof that the footgun is closed ---------
std::string atlas_include_dir() {
    const char* env = std::getenv("ATLAS_INCLUDE_DIR");
    if (env && *env) return std::string(env);
    // The unit suite runs with CWD == atlas/ (the Makefile invokes
    // ./build/unit/<test> from the atlas root), so "." is the portable
    // fallback -- a hardcoded absolute path broke the probe on any other host.
    return std::string(".");
}

const char* kPreamble =
    "#include <vector>\n"
    "#include \"exec/certificate.h\"\n"
    "int main() {\n"
    "  const std::vector<int> map = {0,0};\n"
    "  atlas::GridView grid{1,2,&map};\n"
    "  atlas::TubeState s; s.location=0; s.orientation=0; s.counter_max=3;"
    " s.current_action=atlas::Act::NA;\n"
    "  const std::vector<atlas::AgentState> prev{s};\n"
    "  const std::vector<atlas::Act> req{atlas::Act::W};\n";

// Compile `src` with the unit flags; return the g++ exit status (0 == compiled).
// The captured diagnostics are appended to `diag` so the caller can print them.
int try_compile(const std::string& stage, const std::string& src, std::string& diag) {
    const std::string base = "/tmp/atlas_g1_guard_" + stage;
    const std::string cpp = base + ".cpp";
    const std::string out = base + ".out";
    const std::string err = base + ".err";
    { std::ofstream f(cpp); f << src; }
    const std::string cmd =
        "g++ -std=c++17 -O2 -Wall -Wextra -UNDEBUG -pthread -I" +
        atlas_include_dir() + " " + cpp + " -o " + out + " 2>" + err;
    const int rc = std::system(cmd.c_str());
    const int status = (rc == -1) ? -1 : WEXITSTATUS(rc);
    std::ifstream ef(err);
    std::string line;
    int printed = 0;
    while (std::getline(ef, line) && printed < 4) {
        diag += "    " + line + "\n";
        ++printed;
    }
    return status;
}

void compile_failure_guard_closes_the_footgun() {
    // Positive control: the CORRECT AgentSize forms must still compile.
    std::string pd;
    const int pos = try_compile(
        "positive",
        std::string(kPreamble) +
            "  auto r = atlas::resolve(grid, prev, req, atlas::AgentSize{1.0f});"
            " (void)r;\n"
            "  auto c = atlas::certify(grid, prev, req, atlas::AgentSize{1.0f}, 5);"
            " (void)c;\n  return 0;\n}\n",
        pd);
    check(pos == 0, "positive control: AgentSize call sites still compile");

    // Negative A: three-arg resolve (the missing required agent_size) MUST FAIL.
    std::string da;
    const int neg_resolve3 = try_compile(
        "resolve3",
        std::string(kPreamble) +
            "  auto r = atlas::resolve(grid, prev, req); (void)r;\n"
            "  return 0;\n}\n",
        da);
    check(neg_resolve3 != 0,
          "resolve(grid,prev,req) with three args must fail to compile");

    // Negative B: a bare int in the agent_size slot (the certify(...,5) footgun).
    std::string db;
    const int neg_certifyint = try_compile(
        "certifyint",
        std::string(kPreamble) +
            "  auto c = atlas::certify(grid, prev, req, 5); (void)c;\n"
            "  return 0;\n}\n",
        db);
    check(neg_certifyint != 0,
          "certify(grid,prev,req,5) with a bare int must fail to compile");

    std::printf("compile guard: positive exit=%d, resolve3 exit=%d, certifyint exit=%d\n",
                pos, neg_resolve3, neg_certifyint);
    std::printf("resolve3 g++ diagnostic (excerpt):\n%s", da.c_str());
    std::printf("certifyint g++ diagnostic (excerpt):\n%s", db.c_str());
}

}  // namespace

int main() {
    agent_size_validates_its_input();
    corridor_footgun_value_freezes_but_only_when_spelled_out();
    compile_failure_guard_closes_the_footgun();
    std::printf("agent_size: OK (%d checks)\n", g_checks);
    return 0;
}

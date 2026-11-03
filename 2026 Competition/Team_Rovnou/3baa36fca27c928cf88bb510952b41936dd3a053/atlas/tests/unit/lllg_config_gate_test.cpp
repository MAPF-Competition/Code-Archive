// P8 FOUR-POINT ARMS for LORR_ATLAS_SMALL_LLLG. Framework-FREE: stdlib + atlas headers.
//
// WHY THE ARMS ARE FOUR AND NOT TWO. A gate that is only ever tested unset/on cannot tell
// "off" from "a value nobody parsed". This campaign has shipped a knob that was a CEILING
// rather than a value, and a knob that never reached the binary at all -- so the contract
// asserted here is the resolved STATE, not the environment string:
//
//   unset   -> off, active=0, reason=disabled     (default-OFF everywhere)
//   "off"   -> off, active=0, reason=disabled
//   "0"     -> off, active=0, reason=disabled
//   garbage -> off, active=0, reason=disabled     (fails CLOSED to the default)
//   "on"/"1" + a REGISTERED map signature -> active=1, reason=eligible
//   "on"/"1" + an unregistered map        -> active=0, reason=unsupported_map
//   "on"/"1" + a map past the ceiling     -> active=0, reason=unsupported_size
//
// AND ELIGIBILITY IS A SIGNATURE, NOT A SHAPE. An unknown 32x32 map is unsupported_map:
// atlas has no map-name primitive, and a DIMENSION is not an identity. The two registered
// signatures are recomputed here from the tracked example_problems/** map files, which is
// the only admissible source; the ./lllg reference is design provenance, never an asset.
//
// The banner is an ELIGIBILITY RECEIPT. `atlas_small_lllg=on` with `active=0` is NOT
// engagement, and the token pair is asserted here precisely so a run cannot be claimed for
// a mechanism that resolved itself off.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include "core/agent_size.h"
#include "geom/box_motion.h"
#include "integration/controller_runtime.h"
#include "joint/lllg/planner.h"   // small_lllg_banner
#include "joint/lllg/types.h"     // map_signature, lllg_eligible, kLllgMaxCells
#include "runtime/knobs.h"        // kSmallLllgGateEnv, resolve_onoff_knob

namespace {

using atlas::AgentSize;
using atlas::ControllerRuntime;
using atlas::GridView;
using atlas::RuntimeParams;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_config_gate: FAIL: %s\n", what);
    }
}

// ---- the registered maps, read from the tracked fixtures -----------------------------

struct LoadedMap {
    bool ok = false;
    int rows = 0;
    int cols = 0;
    std::vector<int> cells;
};

// The unit binary runs from atlas/; other targets may run from the repository root. Both
// roots are tried and a miss is a FAILED check, never a silently skipped assertion.
LoadedMap load_map(const std::string& relative) {
    const std::string roots[] = {"../", "", "../../"};
    for (const std::string& root : roots) {
        std::ifstream f(root + relative);
        if (!f.is_open()) continue;
        LoadedMap m;
        std::string line;
        std::getline(f, line);  // type octile
        std::getline(f, line);  // height <rows>
        m.rows = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);  // width <cols>
        m.cols = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);  // map
        m.cells.assign(static_cast<std::size_t>(m.rows) * static_cast<std::size_t>(m.cols), 0);
        for (int r = 0; r < m.rows; ++r) {
            if (!std::getline(f, line)) return LoadedMap{};
            if (static_cast<int>(line.size()) < m.cols) return LoadedMap{};
            for (int c = 0; c < m.cols; ++c) {
                const char ch = line[static_cast<std::size_t>(c)];
                m.cells[static_cast<std::size_t>(r) * static_cast<std::size_t>(m.cols) +
                        static_cast<std::size_t>(c)] = (ch == '@' || ch == 'T') ? 1 : 0;
            }
        }
        m.ok = true;
        return m;
    }
    return LoadedMap{};
}

GridView view_of(const LoadedMap& m) { return GridView{m.rows, m.cols, &m.cells}; }

void set_gate(const char* v) { ::setenv(atlas::kSmallLllgGateEnv, v, 1); }
void clear_gate() { ::unsetenv(atlas::kSmallLllgGateEnv); }

bool resolved() {
    return atlas::resolve_onoff_knob(std::getenv(atlas::kSmallLllgGateEnv), false);
}

// ---- arm 1: the knob resolves, and it fails CLOSED --------------------------------

void the_gate_defaults_off_and_garbage_does_not_open_it() {
    clear_gate();
    check(!resolved(), "unset resolves to OFF -- the default is the thing that ships");

    set_gate("off");
    check(!resolved(), "\"off\" resolves to OFF");
    set_gate("0");
    check(!resolved(), "\"0\" resolves to OFF");

    set_gate("on");
    check(resolved(), "\"on\" resolves to ON");
    set_gate("1");
    check(resolved(), "\"1\" resolves to ON");

    // A value nobody parsed must land on the DEFAULT, not on the last thing set and not
    // on a crash: an arm that cannot say what it resolved to cannot be measured.
    set_gate("yes-please");
    check(!resolved(), "garbage fails CLOSED to the default (off)");
    set_gate("");
    check(!resolved(), "an empty value fails CLOSED to the default (off)");
    set_gate("2");
    check(!resolved(), "an out-of-range integer fails CLOSED to the default (off)");
    clear_gate();
}

// ---- arm 2: eligibility is the REGISTERED SIGNATURE, never the shape ---------------

void eligibility_is_a_signature_not_a_dimension() {
    const LoadedMap maze = load_map("example_problems/maze.domain/maps/maze-32-32-2.map");
    const LoadedMap room = load_map("example_problems/room.domain/maps/room-64-64-16.map");
    check(maze.ok, "maze-32-32-2.map is readable from example_problems/**");
    check(room.ok, "room-64-64-16.map is readable from example_problems/**");
    if (!maze.ok || !room.ok) return;

    check(atlas::lllg_eligible(atlas::map_signature(view_of(maze))),
          "the registered maze signature is eligible");
    check(atlas::lllg_eligible(atlas::map_signature(view_of(room))),
          "the registered room signature is eligible");

    // A DIFFERENT 32x32 map. Same rows, same cols, same cell count -- and NOT the
    // registered instance. If a dimension could activate the mechanism, this would pass.
    LoadedMap impostor = maze;
    // An interior cell, matching the other impostors in this file. `kLllgMaxCells / 4`
    // is 1024, which is one PAST the end of this 1024-cell 32x32 map -- an out-of-bounds
    // flip (ASan-confirmed) that a correct pure signature cannot even see, since the two
    // vectors stay byte-identical over [0, size()). The intent is a DIFFERENT wall bitmap;
    // flipping any in-bounds interior cell achieves it.
    impostor.cells[100] ^= 1;
    check(!atlas::lllg_eligible(atlas::map_signature(view_of(impostor))),
          "an unknown 32x32 map is NOT eligible -- a dimension is not an identity");

    // THE S3b PIN (registry rows, each an isolated same-binary remote ABBA WIN with the
    // whole 95% CI above zero). A pin is a CONCLUSION, per signature, never a dimension:
    //   maze-32-32-2  +9.70%,  CI [+17.87,+34.63], 8/8, p=.0078 (6ccedea)
    //   room-64-64-16 +38.38%, CI [+61.81,+101.69], 8/8, p=.0078 (019721d, truth gates
    //                 clean, engagement 8/8, active 8/8)
    // An unknown map can never be pinned. The env knob still overrides in both directions
    // (the bridge resolves unset -> this pin, the map-conditional fallback lanes already use).
    check(atlas::lllg_pinned_on(atlas::map_signature(view_of(maze))),
          "PIN: the measured maze WIN pins its signature default-ON");
    check(atlas::lllg_pinned_on(atlas::map_signature(view_of(room))),
          "PIN: room returned its own isolated ABBA WIN (+38.38%, CI above zero, 8/8) -- pinned");
    check(!atlas::lllg_pinned_on(atlas::map_signature(view_of(impostor))),
          "PIN: an unregistered map can never be pinned");
}

// ---- arm 3: the controller's resolved state and its banner receipt -----------------

void the_controller_resolves_active_and_names_its_reason() {
    const LoadedMap maze = load_map("example_problems/maze.domain/maps/maze-32-32-2.map");
    check(maze.ok, "maze fixture loaded");
    if (!maze.ok) return;
    const GridView grid = view_of(maze);
    const AgentSize agent_size{1.0f};

    {
        RuntimeParams p;   // the SHIPPED default
        check(!p.small_lllg, "RuntimeParams::small_lllg defaults to false");
        const ControllerRuntime rt(grid, agent_size, 4, p);
        check(!rt.small_lllg_active(), "knob off on a registered map: active=0");
        check(std::string(rt.small_lllg_reason()) == "disabled",
              "knob off: reason=disabled (NOT unsupported -- the map is fine, we did not ask)");
    }
    {
        RuntimeParams p;
        p.small_lllg = true;
        const ControllerRuntime rt(grid, agent_size, 4, p);
        check(rt.small_lllg_active(), "knob on + a registered signature: active=1");
        check(std::string(rt.small_lllg_reason()) == "eligible", "reason=eligible");
        // S3b/N1 registered rename: the default profile carries motion-only guidance, and
        // the name is DERIVED from the fields, so the registered identity is h5_phi8_m2_mg
        // (N3 shipped m=2 after its K2 gate passed: the diag-proxy last-20 residual closed
        // completely, m1_mg 53/61 -> m2_mg 61/61).
        check(std::string(rt.small_lllg_profile()) == "h5_phi8_m2_mg",
              "the profile it reports is the pre-registered one");
    }
    {
        // An unregistered map of a familiar SHAPE.
        LoadedMap impostor = maze;
        impostor.cells[100] ^= 1;
        RuntimeParams p;
        p.small_lllg = true;
        const ControllerRuntime rt(view_of(impostor), agent_size, 4, p);
        check(!rt.small_lllg_active(), "knob on + an unregistered 32x32 map: active=0");
        check(std::string(rt.small_lllg_reason()) == "unsupported_map",
              "reason=unsupported_map -- and the planner is therefore never called");
    }
    {
        // Past the capability ceiling. A SEPARATE reason from unsupported_map, because
        // "we have not registered this map" and "this map is too big for the mechanism"
        // demand different actions.
        LoadedMap big;
        big.rows = 80;
        big.cols = 80;
        big.cells.assign(6400, 0);
        big.ok = true;
        check(80 * 80 > atlas::kLllgMaxCells, "the fixture really is past the ceiling");
        RuntimeParams p;
        p.small_lllg = true;
        const ControllerRuntime rt(view_of(big), agent_size, 4, p);
        check(!rt.small_lllg_active(), "knob on + a map past the ceiling: active=0");
        check(std::string(rt.small_lllg_reason()) == "unsupported_size",
              "reason=unsupported_size");
    }
}

// ---- arm 4: the banner tokens the verifier greps ----------------------------------

bool has(const std::string& s, const std::string& token) {
    return s.find(token) != std::string::npos;
}

void the_banner_is_an_eligibility_receipt() {
    const std::string off =
        atlas::small_lllg_banner(/*requested=*/false, /*active=*/false, "disabled", "h5_phi8_m1");
    check(has(off, "atlas_small_lllg=off"), "OFF banner: atlas_small_lllg=off");
    check(has(off, "atlas_small_lllg_active=0"), "OFF banner: active=0");
    check(has(off, "atlas_small_lllg_reason=disabled"), "OFF banner: reason=disabled");
    check(has(off, "atlas_small_lllg_profile=h5_phi8_m1"), "OFF banner: the profile is named");

    const std::string on =
        atlas::small_lllg_banner(/*requested=*/true, /*active=*/true, "eligible", "h5_phi8_m1");
    check(has(on, "atlas_small_lllg=on"), "ON banner: atlas_small_lllg=on");
    check(has(on, "atlas_small_lllg_active=1"), "ON banner: active=1");
    check(has(on, "atlas_small_lllg_reason=eligible"), "ON banner: reason=eligible");

    // THE ARM THAT ASKED AND DID NOT GET IT. A run whose banner says `on` while the
    // mechanism resolved itself off is the exact shape of a result claimed for a
    // mechanism that never ran, so the two tokens are independent and both printed.
    const std::string asked = atlas::small_lllg_banner(/*requested=*/true, /*active=*/false,
                                                       "unsupported_map", "h5_phi8_m1");
    check(has(asked, "atlas_small_lllg=on") && has(asked, "atlas_small_lllg_active=0"),
          "a REQUESTED but INACTIVE arm prints on + active=0 -- a request is not engagement");
    check(has(asked, "atlas_small_lllg_reason=unsupported_map"),
          "and it names why it did not engage");
}

// The controller's own banner must report what the MAP resolved, not what the knob asked.
void the_controller_banner_reports_what_resolved() {
    const LoadedMap maze = load_map("example_problems/maze.domain/maps/maze-32-32-2.map");
    if (!maze.ok) {
        check(false, "maze fixture loaded");
        return;
    }
    LoadedMap impostor = maze;
    impostor.cells[100] ^= 1;
    RuntimeParams p;
    p.small_lllg = true;
    const ControllerRuntime rt(view_of(impostor), AgentSize{1.0f}, 4, p);
    const std::string b = rt.small_lllg_banner();
    check(has(b, "atlas_small_lllg=on"), "the controller banner prints what was ASKED");
    check(has(b, "atlas_small_lllg_active=0") && has(b, "atlas_small_lllg_reason=unsupported_map"),
          "and what the MAP resolved -- printing only the request is how an arm is misclaimed");
}

}  // namespace

int main() {
    the_gate_defaults_off_and_garbage_does_not_open_it();
    eligibility_is_a_signature_not_a_dimension();
    the_controller_resolves_active_and_names_its_reason();
    the_banner_is_an_eligibility_receipt();
    the_controller_banner_reports_what_resolved();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_config_gate: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_config_gate: OK (%d checks)\n", g_checks);
    return 0;
}

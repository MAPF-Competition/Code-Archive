// Unit tests for src/dp_fork/map_config.h — public-map signature dispatch.
//
// This pins semantic map defaults that grep guards cannot prove, especially
// helper-applied trailing flags such as MapConfig.sa_anneal.
#include <cassert>
#include <cstring>
#include <string>

#include "../src/dp_fork/map_config.h"

static SharedEnvironment make_env(int rows, int cols,
                                  const char* map_name = "") {
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.map_name = map_name;
    return env;
}

static void expect_map(int rows, int cols, const char* name,
                       bool sa_anneal) {
    SharedEnvironment env = make_env(rows, cols);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(std::strcmp(cfg.name, name) == 0);
    assert(cfg.sa_anneal == sa_anneal);
}

static void test_sa_map_defaults() {
    expect_map(64, 64, "random-or-room", true);
    expect_map(256, 256, "boston", true);

    expect_map(140, 500, "fulfill", false);
    expect_map(32, 32, "maze", false);
    expect_map(656, 1491, "orz900d", false);
    expect_map(1912, 1800, "iron", false);
    expect_map(1800, 1912, "iron", false);
    expect_map(7, 9, "unknown", false);
}

static SharedEnvironment make_wall_signature_env(bool room_like) {
    SharedEnvironment env = make_env(64, 64);
    env.map.assign(64 * 64, 0);
    if (!room_like) {
        return env;
    }
    for (int x = 0; x < 64; ++x) {
        if (x == 8 || x == 24 || x == 40 || x == 56) continue;
        env.map[16 * 64 + x] = 1;
        env.map[32 * 64 + x] = 1;
        env.map[48 * 64 + x] = 1;
    }
    for (int y = 0; y < 64; ++y) {
        if (y == 8 || y == 24 || y == 40 || y == 56) continue;
        env.map[y * 64 + 16] = 1;
        env.map[y * 64 + 32] = 1;
        env.map[y * 64 + 48] = 1;
    }
    return env;
}

static void test_room_random_split() {
    {
        SharedEnvironment env = make_env(64, 64, "room-64-64-16.map");
        const DPFork::MapConfig cfg = DPFork::identify_map(&env);
        assert(std::strcmp(cfg.name, "room") == 0);
        assert(cfg.sa_anneal);
    }
    {
        SharedEnvironment env = make_env(64, 64, "random-64-64-10.map");
        const DPFork::MapConfig cfg = DPFork::identify_map(&env);
        assert(std::strcmp(cfg.name, "random") == 0);
        assert(cfg.sa_anneal);
    }
    {
        SharedEnvironment env = make_wall_signature_env(true);
        const DPFork::MapConfig cfg = DPFork::identify_map(&env);
        assert(std::strcmp(cfg.name, "room") == 0);
    }
    {
        SharedEnvironment env = make_wall_signature_env(false);
        const DPFork::MapConfig cfg = DPFork::identify_map(&env);
        assert(std::strcmp(cfg.name, "random-or-room") == 0);
    }
}

static void test_door_detour_room_default() {
    {
        SharedEnvironment env = make_env(64, 64, "room-64-64-16.map");
        assert(DPFork::identify_map(&env).door_detour == true);
    }
    {
        SharedEnvironment env = make_wall_signature_env(true);
        assert(DPFork::identify_map(&env).door_detour == true);
    }
    {
        SharedEnvironment env = make_env(110, 120);
        env.map.assign(env.rows * env.cols, 0);
        for (int row = 20; row < env.rows; row += 20) {
            for (int col = 0; col < env.cols; ++col) {
                if ((col % 20) != 10) env.map[row * env.cols + col] = 1;
            }
        }
        for (int col = 20; col < env.cols; col += 20) {
            for (int row = 0; row < env.rows; ++row) {
                if ((row % 20) != 10) env.map[row * env.cols + col] = 1;
            }
        }
        assert(DPFork::identify_map(&env).door_detour == true);
    }
    {
        SharedEnvironment env = make_env(64, 64, "random-64-64-10.map");
        assert(DPFork::identify_map(&env).door_detour == false);
    }
    {
        SharedEnvironment env = make_env(32, 32);
        assert(DPFork::identify_map(&env).door_detour == false);
    }
    {
        SharedEnvironment env = make_env(7, 9);
        assert(DPFork::identify_map(&env).door_detour == false);
    }
}

// local_phi (SM2(b) tie-mode) is pinned rand-ONLY: a 2026-07-04 dev sweep held
// +1.3..3.5% on rand across 600/800/1200t, while orz was -12% and maze
// sign-flipped, so no other map ships it. This locks the rand-only scope.
static void test_local_phi_pin() {
    {  // eval random is random-64-64-10 (64x64) — that map ships local_phi.
        SharedEnvironment env = make_env(64, 64, "random-64-64-10.map");
        assert(DPFork::identify_map(&env).local_phi == true);
    }
    {  // random-32-32-20 is MAZE-dimensioned (32x32): the r==32&&c==32 branch
       // returns maze config (no local_phi) regardless of name. Not an eval
       // map; corrected from the mistaken "eval rand is 32x32" assumption.
        SharedEnvironment env = make_env(32, 32, "random-32-32-20.map");
        assert(DPFork::identify_map(&env).local_phi == false);
    }
    {  // maze: sign-flipped in the sweep -> OFF.
        SharedEnvironment env = make_env(32, 32, "maze-32-32-2.map");
        assert(DPFork::identify_map(&env).local_phi == false);
    }
    {  // room: marginal -> OFF.
        SharedEnvironment env = make_env(64, 64, "room-64-64-16.map");
        assert(DPFork::identify_map(&env).local_phi == false);
    }
    {  // boston (256x256): OFF.
        SharedEnvironment env = make_env(256, 256, "boston.map");
        assert(DPFork::identify_map(&env).local_phi == false);
    }
}

static void expect_cap(int rows, int cols, int cap_agents,
                       const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.cap_agents == cap_agents);
}

static void test_caps() {
    // iron cap=6000 (2026-07-02): 32-core box, padded guide build, iron-10k
    // @3000t production-timing, unimodal curve 1750=2047 / 2500=2278 /
    // 3500=2416 / 6000=2701 (+32%) / 8000=1485 / 10000=1084. The old 1750
    // knee was a short-horizon/12-core artifact.
    expect_cap(1912, 1800, 6000);
    expect_cap(1800, 1912, 6000);
    // orz keeps its validated cap; uncapped maps stay 0.
    expect_cap(656, 1491, 1200);
    // room cap=100: 2026-06-25 remote 3000t 4-seed A/B showed 4/4 wins,
    // mean +46.75 tasks over base, 95% CI [15.37, 78.13] for B-A. Random
    // stays uncapped until measured independently.
    expect_cap(64, 64, 100, "room-64-64-16.map");
    expect_cap(64, 64, 0, "random-64-64-10.map");
}

static void expect_epibt_probe(int rows, int cols, bool enabled,
                               const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    assert(DPFork::identify_map(&env).epibt_probe == enabled);
}

static void test_epibt_probe_pin() {
    // USER-COMMANDED both-plans probe (2026-07-04): OP-track EPIBT+op-SA pinned
    // on the plan-target maps (maze/room/rand/fulfill), OFF on iron/orz/bos
    // (no plan proposed generation there). KNOWN -13..-40% regression; this is
    // an eval datapoint by explicit command, revertible.
    // REVERTED 2026-07-05: eval probe (4768e87) scored 3.229 vs 5.903 — EPIBT
    // corridor-gridlocks on dense fulfill (0 tasks, NOT deadline overrun). The
    // epibt_probe infra stays (default-OFF, inert without pins); no map pins it.
    expect_epibt_probe(32, 32, false);                        // maze
    expect_epibt_probe(64, 64, false, "room-64-64-16.map");   // room
    expect_epibt_probe(64, 64, false, "random-64-64-10.map"); // random
    expect_epibt_probe(140, 500, false);                      // fulfill
    expect_epibt_probe(1912, 1800, false);                    // iron
    expect_epibt_probe(656, 1491, false);                     // orz OFF
    expect_epibt_probe(256, 256, false);                      // boston OFF
}

static void test_static_guide_pin() {
    // GGO-G1 ship (docs/GGO_G1_IMPL.md): random-64-64-10 pins the CMA-optimized
    // .w static guidance field (arm B: FW-keep + lambda*base). Other maps stay
    // OFF (nullptr = HEAD byte-identical). random is name-based (64x64 random).
    {
        SharedEnvironment env = make_env(64, 64, "random-64-64-10.map");
        const auto mc = DPFork::identify_map(&env);
        assert(mc.static_guide_w != nullptr);
        assert(mc.static_guide_lambda == 43);
        assert(mc.static_guide_fwkeep == true);
    }
    // iron / orz / boston / room / maze / fulfill: static guide OFF (HEAD).
    for (auto rc : {std::pair<int,int>{1912,1800}, {656,1491}, {256,256},
                    {32,32}, {140,500}}) {
        SharedEnvironment env = make_env(rc.first, rc.second);
        assert(DPFork::identify_map(&env).static_guide_w == nullptr);
    }
    {  // room (64x64 room-signature) also OFF
        SharedEnvironment env = make_env(64, 64, "room-64-64-16.map");
        assert(DPFork::identify_map(&env).static_guide_w == nullptr);
    }
}

static void test_fraction_cap() {
    // fulfill fraction cap (2026-07-03): the absolute cap 6000 was measured at
    // proxy teamSize 7500 (=park 20%, +29% @3000t, "still rising"). The real
    // fulfill-B submission (b011819) came back FLAT => hidden teamSize <= 6000
    // and the cap never fired. cap = max(6000, 0.8*N) extends the MEASURED
    // <=20%-parked ratio to larger hidden fleets, EVIDENCE-SCOPED: it changes
    // behavior only for N > 7500 (0.8*7500 = 6000 = the measured optimum,
    // byte-identical there); N <= 6000 stays cap-inert + DEFAULT route (seal).
    SharedEnvironment fulfill = make_env(140, 500);
    const DPFork::MapConfig fc = DPFork::identify_map(&fulfill);
    assert(fc.cap_fraction > 0.79 && fc.cap_fraction < 0.81);
    assert(DPFork::effective_cap_agents(fc, 2500) == 6000);   // A/C-like: inert (cap >= N)
    assert(DPFork::effective_cap_agents(fc, 6999) == 6000);   // below fraction reach
    assert(DPFork::effective_cap_agents(fc, 7500) == 6000);   // = measured optimum (unchanged)
    assert(DPFork::effective_cap_agents(fc, 10000) == 8000);  // extrapolated 20%-parked
    // iron keeps the absolute 6000 (fraction unused: 0.6*10000 = 6000 anyway,
    // and the box curve pinned 6000 directly).
    SharedEnvironment iron = make_env(1912, 1800);
    const DPFork::MapConfig ic = DPFork::identify_map(&iron);
    assert(ic.cap_fraction == 0.0);
    assert(DPFork::effective_cap_agents(ic, 10000) == 6000);
    // uncapped maps stay uncapped regardless of N.
    SharedEnvironment rnd = make_env(64, 64, "random-64-64-10.map");
    assert(DPFork::effective_cap_agents(DPFork::identify_map(&rnd), 10000) == 0);
}

static void expect_alt_fallback(int rows, int cols, bool enabled,
                                const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    assert(DPFork::identify_map(&env).alt_fallback == enabled);
}

static void test_alt_fallback_pin() {
    // iron ALT gradient fallback REVERTED (2026-07-04): the +10.26%
    // @iron_proxy_6000 3000t was a PROXY ARTIFACT. On TRUE iron (10k agents,
    // up to 60k ticks) the submission came back iron 56,186 -> 4,487 (score
    // 0.615 -> 0.049, -92%) = proxy->true sign flip #3 (after gpu_dist -49%
    // and S0a). Mechanism = the documented "tighter goal guidance funnels the
    // dense fleet into congestion" law (gpu_dist exact-dist -49% / flow_op
    // gridlock / phi first-key -14% all the same). Manhattan's looser bound
    // disperses better at true iron density. LORR_ALT=on stays as a probe.
    expect_alt_fallback(1912, 1800, false);
    expect_alt_fallback(1800, 1912, false);
    expect_alt_fallback(656, 1491, false);
    expect_alt_fallback(140, 500, false);
    expect_alt_fallback(64, 64, false);
    expect_alt_fallback(256, 256, false);
}

static void expect_deadline_guide_order(int rows, int cols, bool enabled) {
    SharedEnvironment env = make_env(rows, cols);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.deadline_guide_order == enabled);
}

static void test_deadline_guide_order_gate() {
    // Production regression posture: deadline-aware guide ordering can starve
    // agents when guide rebuild budget is exhausted on large congested maps.
    // Keep it opt-in only; no production map default enables it.
    expect_deadline_guide_order(1912, 1800, false);
    expect_deadline_guide_order(1800, 1912, false);
    expect_deadline_guide_order(656, 1491, false);
    expect_deadline_guide_order(140, 500, false);
    expect_deadline_guide_order(64, 64, false);
}

static void expect_rot_rank(int rows, int cols, bool enabled) {
    SharedEnvironment env = make_env(rows, cols);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.rot_rank == enabled);
}

static void test_rot_rank_gate() {
    // 2026-06-25 remote maze 3000t 12-seed A/B: rot-rank won by +25.75
    // tasks on average, 95% CI [+10.12,+41.38] for B-A. Other maps stay
    // off until separately measured.
    expect_rot_rank(32, 32, true);
    expect_rot_rank(64, 64, false);
    expect_rot_rank(656, 1491, false);
    expect_rot_rank(1912, 1800, false);
}

static void expect_turn_w(int rows, int cols, int expected,
                          const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.turn_w == expected);
}

static void test_turn_w_map_defaults() {
    // 2026-07-02 remote 3000t 12-seed A/B:
    // random LORR_TURN_W=2 won 12/12, mean +52.25 tasks over base,
    // 95% CI [+45.84,+58.66]. Maze was neutral (mean -0.33 for the enabled arm,
    // CI includes 0), so maze stays 0.
    // boston LORR_TURN_W=2 won 12/12, off 1477 -> turn_w2 1528 = +3.46%,
    // mean +51.2 tasks, 95% CI ~[+43,+60], sign-test p~=0.0005 (2026-07-02
    // remote 3000t 12-seed A/B) -> boston ships W=2 too.
    // room was DIRECTION-positive but NS (+2.57%, CI [-28.00,+8.33] crosses 0,
    // p=0.39, 12 seeds) -> stays 0 pending seed escalation.
    expect_turn_w(64, 64, 0, "random-64-64-10.map");  // REVERTED: prod {6464,6529} vs pre {6878-7178} = -7.2%, no overlap
    expect_turn_w(32, 32, 0);                         // maze
    expect_turn_w(64, 64, 0, "room-64-64-16.map");    // room (NS at n=12)
    expect_turn_w(64, 64, 0);                         // ambiguous fallback
    expect_turn_w(140, 500, 0);                       // fulfill
    expect_turn_w(256, 256, 0);                       // boston REVERTED: prod inconclusive (ranges overlap), shared mechanism with rand's solid negative
    expect_turn_w(656, 1491, 0);                      // orz900d
    expect_turn_w(1912, 1800, 0);                     // iron
}

static void expect_fw_ms_cap(int rows, int cols, int expected_ms,
                             const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.fw_ms_cap == expected_ms);
}

static void expect_fw_replan_cap(int rows, int cols, int expected_cap,
                                 const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.fw_replan_cap == expected_cap);
}

static void expect_guide_share(int rows, int cols, int expected_share,
                               const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.guide_share == expected_share);
}

static void expect_guide_admit_fill(int rows, int cols, bool expected_enabled,
                                    const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.guide_admit_fill == expected_enabled);
}

// FW-CAP REGRESSION LOCK (2026-06-26). The Frank-Wolfe wall-slice cap
// (6958d1f "bench profiling defaults and fw cap" / b6c48cc) CAUSED the
// production -32% regression. Capping truncates the FW flow field mid-pass,
// starving the congestion-avoidance guidance that IS the warehouse +90%
// lever. Apples-to-apples vs the uncapped GOOD 9d93324 (the 104,914-task
// peak): fulfill -50%, bos -20%, orz -16%, random -4% when capped. A later
// iron-only fw_ms=75 attempt was rejected by official Main Combined evidence:
// submission 9ca1501 lost 533 iron tasks and 10274 total tasks versus ac3f139.
// All maps therefore ship uncapped FW unless a future official run proves a cap.
// Pinned PER MAP -- not via the global default alone -- so a future
// global-default change can never silently re-cap a single map (which is
// exactly how the 10ms->1ms working-tree drift slipped in).
static void test_fw_ms_map_defaults() {
    expect_fw_ms_cap(140, 500, -1);                      // fulfill (warehouse)
    expect_fw_ms_cap(32, 32, -1);                        // maze
    expect_fw_ms_cap(64, 64, -1);                        // random-or-room fallback
    expect_fw_ms_cap(64, 64, -1, "random-64-64-10.map"); // random
    expect_fw_ms_cap(64, 64, -1, "room-64-64-16.map");   // room
    expect_fw_ms_cap(256, 256, -1);                      // boston (bos)
    expect_fw_ms_cap(656, 1491, -1);                     // orz900d
    expect_fw_ms_cap(1912, 1800, -1);                    // iron
    expect_fw_ms_cap(1800, 1912, -1);                    // iron (transposed)
    expect_fw_ms_cap(7, 9, -1);                          // unknown fallback
}

static void test_fw_replan_cap_map_defaults() {
    expect_fw_replan_cap(140, 500, 0);                      // fulfill (warehouse)
    expect_fw_replan_cap(32, 32, 0);                        // maze
    expect_fw_replan_cap(64, 64, 0);                        // random-or-room fallback
    expect_fw_replan_cap(64, 64, 0, "random-64-64-10.map"); // random
    expect_fw_replan_cap(64, 64, 0, "room-64-64-16.map");   // room
    expect_fw_replan_cap(256, 256, 0);                      // boston (bos)
    expect_fw_replan_cap(656, 1491, 0);                     // orz900d
    expect_fw_replan_cap(1912, 1800, 0);                    // iron
    expect_fw_replan_cap(7, 9, 0);                          // unknown fallback
}

static void test_guide_share_map_defaults() {
    // O1-D: only orz shifts the shared flow budget toward guide A* by default.
    // Other maps keep guide_share=-1 so guide/FW deadlines are byte-identical
    // unless LORR_GUIDE_SHARE explicitly overrides them.
    expect_guide_share(656, 1491, 80);                     // orz900d
    expect_guide_share(140, 500, -1);                      // fulfill
    expect_guide_share(32, 32, -1);                        // maze
    expect_guide_share(64, 64, -1, "random-64-64-10.map"); // random
    expect_guide_share(64, 64, -1, "room-64-64-16.map");   // room
    expect_guide_share(256, 256, -1);                      // boston
    expect_guide_share(1912, 1800, -1);                    // iron
    expect_guide_share(1800, 1912, -1);                    // iron transposed
    expect_guide_share(7, 9, -1);                          // unknown fallback
}

static void test_guide_admit_fill_map_defaults() {
    // O1-D(ii): only orz converts guide admission from quota-bound to
    // deadline-bound by default; every other map keeps the measured route.
    expect_guide_admit_fill(656, 1491, true);                      // orz900d
    expect_guide_admit_fill(140, 500, false);                      // fulfill
    expect_guide_admit_fill(32, 32, false);                        // maze
    expect_guide_admit_fill(64, 64, false, "random-64-64-10.map"); // random
    expect_guide_admit_fill(64, 64, false, "room-64-64-16.map");   // room
    expect_guide_admit_fill(256, 256, false);                      // boston
    expect_guide_admit_fill(1912, 1800, false);                    // iron
    expect_guide_admit_fill(1800, 1912, false);                    // iron transposed
    expect_guide_admit_fill(7, 9, false);                          // unknown fallback
}


static void expect_global_assign(int rows, int cols, bool ga,
                                 const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.global_assign == ga);
}

// FULFILL DEFAULT-SCHEDULER LOCK (2026-06-30). Official Main Combined evidence
// showed the density-scaled fulfill gap collapsing hardest on fulfill-B, and
// local assign_summary.csv showed the stock default scheduler beating the
// global/mincost custom assignment arms. Keep fulfill's map default OFF so the
// corridor policy can route the 140x500 warehouse to the DEFAULT scheduler
// unless LORR_GLOBAL_ASSIGN is explicitly enabled for an A/B.
static void test_global_assign_map_defaults() {
    expect_global_assign(140, 500, false);                      // fulfill: OFF (default scheduler route)
    expect_global_assign(32, 32, false);                        // maze
    expect_global_assign(64, 64, false, "room-64-64-16.map");   // room
    expect_global_assign(64, 64, false, "random-64-64-10.map"); // random
    expect_global_assign(256, 256, false);                      // boston
    expect_global_assign(656, 1491, false);                     // orz900d
    expect_global_assign(1912, 1800, false);                    // iron
    expect_global_assign(1800, 1912, false);                    // iron (transposed)
    expect_global_assign(7, 9, false);                          // unknown fallback
}

static void expect_guide_par(int rows, int cols, bool enabled, int batch,
                             bool below_large_gate_eligible = false,
                             const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.guide_par == enabled);
    assert(cfg.guide_par_batch == batch);
    assert(cfg.guide_par_below_large_gate == below_large_gate_eligible);
}

static void test_guide_par_map_defaults() {
    // iron ships parallel guide-path builds by default after the deterministic
    // guide-A* tie-break fixed the prior race-confounded regression. The env
    // gate remains the explicit A/B kill-switch. Fulfill/warehouse is eligible
    // for explicit LORR_GUIDE_PAR=on below the 90k large-map gate, but it does
    // not ship enabled until an A/B validates it.
    expect_guide_par(1912, 1800, true, 256);
    expect_guide_par(1800, 1912, true, 256);
    expect_guide_par(140, 500, false, 128, true);
    expect_guide_par(32, 32, false, 0);
    expect_guide_par(64, 64, false, 0, false, "room-64-64-16.map");
    expect_guide_par(64, 64, false, 0, false, "random-64-64-10.map");
    // boston (256x256, 47768 walkable < 90k gate): FW-bound like fulfill, so
    // LORR_GUIDE_PAR=on is made an available below-gate experiment lever
    // (batch 128). Ships OFF (guide_par == false); only the env opt-in engages
    // it. This is guide-phase parallelism only -- it does NOT touch the
    // dominant single-core FW loop, so it is a lever, not a 32-core default.
    expect_guide_par(256, 256, false, 128, true);
    // orz (656x1491, > 90k cells): already large-map eligible, so
    // LORR_GUIDE_PAR=on is a live lever without a below-gate pin.
    expect_guide_par(656, 1491, false, 0);
    expect_guide_par(7, 9, false, 0);
}

static void expect_guidance_mode(int rows, int cols,
                                 DPFork::GuidanceMode expected,
                                 const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.guidance_mode == expected);
}

static void test_guidance_mode_selector() {
    // The selector encodes the research split: corridor/warehouse maps keep
    // global guidance; maze/room/random maps use local guidance.
    expect_guidance_mode(140, 500, DPFork::GuidanceMode::kGlobal);
    expect_guidance_mode(32, 32, DPFork::GuidanceMode::kLocal);
    expect_guidance_mode(64, 64, DPFork::GuidanceMode::kLocal,
                         "room-64-64-16.map");
    expect_guidance_mode(64, 64, DPFork::GuidanceMode::kLocal,
                         "random-64-64-10.map");
    expect_guidance_mode(64, 64, DPFork::GuidanceMode::kLocal);
    expect_guidance_mode(7, 9, DPFork::GuidanceMode::kGlobal);
}

// Repair-plan §4.6: per-candidate first-portal reassignment must be
// separable from the portal-phase arm it rides in (LORR_ANNEAL_EXEC), or
// every A/B confounds the two. The gate is the knob AND wired local
// guidance; neither alone activates the mechanism.
static void test_portal_reseed_gate() {
    assert(!DPFork::portal_reseed_active(false, DPFork::GuidanceMode::kGlobal));
    assert(!DPFork::portal_reseed_active(true, DPFork::GuidanceMode::kGlobal));
    assert(!DPFork::portal_reseed_active(false, DPFork::GuidanceMode::kLocal));
    assert(DPFork::portal_reseed_active(true, DPFork::GuidanceMode::kLocal));
    // Env intent: opt-in, default OFF.
    assert(!DPFork::parse_portal_reseed(nullptr));
    assert(!DPFork::parse_portal_reseed("off"));
    assert(!DPFork::parse_portal_reseed("0"));
    assert(DPFork::parse_portal_reseed("on"));
    assert(DPFork::parse_portal_reseed("1"));
}

// Repair-plan Phase 3 (P0-3): the anytime replay evaluates a zero-delay,
// zero-in-flight optimistic world (measured delay_blocked ratio 0.194 on
// room). Both fidelity knobs default to the incumbent behavior; value/flag
// parsing is pinned here so a typo'd env cannot silently evaluate the wrong
// world.
static void test_anneal_replay_fidelity_knobs() {
    assert(DPFork::parse_anneal_replay_delay_p(nullptr) == 0.0);
    assert(DPFork::parse_anneal_replay_delay_p("") == 0.0);
    assert(DPFork::parse_anneal_replay_delay_p("bogus") == 0.0);
    assert(DPFork::parse_anneal_replay_delay_p("0.194") == 0.194);
    assert(DPFork::parse_anneal_replay_delay_p("-0.5") == 0.0);  // clamp
    assert(DPFork::parse_anneal_replay_delay_p("1.5") == 1.0);   // clamp
    assert(!DPFork::parse_anneal_replay_inflight(nullptr));
    assert(!DPFork::parse_anneal_replay_inflight("off"));
    assert(!DPFork::parse_anneal_replay_inflight("0"));
    assert(DPFork::parse_anneal_replay_inflight("on"));
    assert(DPFork::parse_anneal_replay_inflight("1"));
}

// Repair-plan Phase 1 (P0-1): guidance_mode must stop being a config-only
// no-op. The planner mirrors MapConfig.guidance_mode into this process-wide
// slot during initialize; candidate generation gates on the slot, and the
// [MapConfig] banner prints it so verify_knobs can assert engagement.
static void test_live_guidance_mode_wiring() {
    assert(DPFork::live_guidance_mode() == DPFork::GuidanceMode::kGlobal);
    SharedEnvironment env = make_env(64, 64, "room-64-64-16.map");
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    DPFork::live_guidance_mode() = cfg.guidance_mode;
    assert(DPFork::live_guidance_mode() == DPFork::GuidanceMode::kLocal);
    assert(std::strcmp(DPFork::guidance_mode_name(
               DPFork::live_guidance_mode()), "local") == 0);
    DPFork::live_guidance_mode() = DPFork::GuidanceMode::kGlobal;
    assert(std::strcmp(DPFork::guidance_mode_name(
               DPFork::live_guidance_mode()), "global") == 0);
}

static void expect_anytime_strategy(
        int rows, int cols, DPFork::AnytimeStrategy expected,
        const char* map_name = "") {
    SharedEnvironment env = make_env(rows, cols, map_name);
    assert(DPFork::identify_map(&env).anytime_strategy == expected);
}

// Candidate generation is a per-map policy. Room receives portal phasing;
// other maps retain the existing stuck-targeted generator until each map has
// its own measured mechanism.
static void test_anytime_strategy_selector() {
    expect_anytime_strategy(
        64, 64, DPFork::AnytimeStrategy::kPortalPhase,
        "room-64-64-16.map");
    expect_anytime_strategy(
        64, 64, DPFork::AnytimeStrategy::kStuckPerturb,
        "random-64-64-10.map");
    expect_anytime_strategy(
        32, 32, DPFork::AnytimeStrategy::kStuckPerturb);
    expect_anytime_strategy(
        140, 500, DPFork::AnytimeStrategy::kStuckPerturb);
    expect_anytime_strategy(
        7, 9, DPFork::AnytimeStrategy::kStuckPerturb);

    // Eval-sized room maps are identified structurally, not by the 64x64
    // development proxy dimensions. Long wall strokes with periodic portals
    // must select the same room strategy.
    SharedEnvironment room_eval = make_env(110, 120);
    room_eval.map.assign(110 * 120, 0);
    for (int row = 20; row < 110; row += 20) {
        for (int col = 0; col < 120; ++col) {
            if ((col % 20) != 10) room_eval.map[row * 120 + col] = 1;
        }
    }
    for (int col = 20; col < 120; col += 20) {
        for (int row = 0; row < 110; ++row) {
            if ((row % 20) != 10) room_eval.map[row * 120 + col] = 1;
        }
    }
    const DPFork::MapConfig room_eval_cfg = DPFork::identify_map(&room_eval);
    assert(std::strcmp(room_eval_cfg.name, "room") == 0);
    assert(room_eval_cfg.anytime_strategy ==
           DPFork::AnytimeStrategy::kPortalPhase);
    // Structural recognition must select only the default-OFF experiment.
    // It must not silently transfer 64x64 proxy pins to a different instance.
    assert(room_eval_cfg.cap_agents == 0);
    assert(room_eval_cfg.sa_anneal == false);
    assert(room_eval_cfg.guidance_mode == DPFork::GuidanceMode::kGlobal);
}

// The 2026 map set has NO separate "warehouse"/"sortation" map (those were
// 2024 instances). The warehouse competition problem (warehouse_long_corridor
// _large, 140x500) resolves to "fulfill". Pin that identify_map never yields
// the legacy names, so an audit can never again treat "warehouse" as a
// distinct, global_assign-off map.
static void test_no_warehouse_sortation_alias() {
    const int dims[][2] = {
        {140, 500}, {32, 32}, {64, 64}, {256, 256},
        {656, 1491}, {1912, 1800}, {1800, 1912}, {7, 9},
    };
    for (const auto& d : dims) {
        SharedEnvironment env = make_env(d[0], d[1]);
        const DPFork::MapConfig cfg = DPFork::identify_map(&env);
        assert(std::strcmp(cfg.name, "warehouse") != 0);
        assert(std::strcmp(cfg.name, "sortation") != 0);
    }
    SharedEnvironment wh = make_env(140, 500, "warehouse_long_corridor_large.map");
    assert(std::strcmp(DPFork::identify_map(&wh).name, "fulfill") == 0);
}

// Dimension dispatch is EXACT (no size thresholds): off-by-one and transpose
// fall through to "unknown". Pins that the 140x500 warehouse cannot be
// mis-identified, and that iron is the ONLY transposition-symmetric map.
static void test_dimension_dispatch_edges() {
    auto name_of = [](int r, int c) {
        SharedEnvironment env = make_env(r, c);
        return std::string(DPFork::identify_map(&env).name);
    };
    assert(name_of(140, 500) == "fulfill");
    assert(name_of(140, 499) == "unknown");
    assert(name_of(139, 500) == "unknown");
    assert(name_of(141, 500) == "unknown");
    assert(name_of(500, 140) == "unknown");   // transpose of fulfill is NOT fulfill
    assert(name_of(1912, 1800) == "iron");
    assert(name_of(1800, 1912) == "iron");    // iron is transposition-symmetric
    assert(name_of(0, 0) == "unknown");
    assert(name_of(1, 1) == "unknown");
    assert(name_of(-1, -1) == "unknown");
}

// CAP-IDLE INVARIANT (2026-06-26 [TICKACT] finding). The round per-tick
// "assigned" counts (room=100, orz=1200, iron=1750) are deliberate caps; the
// probe's "stalled" agents on those maps are parked id>=cap idle agents
// (goal=-1), NOT congestion. Uncapped maps (fulfill/random/boston/maze) assign
// every agent (cap_agents==0). Pin both halves of that finding.
static void test_caps_uncapped_and_invariant() {
    expect_cap(140, 500, 6000);                    // fulfill density throttle (no-op below teamSize 6000)
    expect_cap(256, 256, 0);                       // boston uncapped
    expect_cap(32, 32, 0);                         // maze uncapped
    expect_cap(64, 64, 0, "random-64-64-10.map");  // random uncapped
    expect_cap(64, 64, 100, "room-64-64-16.map");  // room capped
    expect_cap(656, 1491, 1200);                   // orz capped
    expect_cap(1912, 1800, 6000);                  // iron capped
    // 0 is the sentinel for "no cap"; capped maps are strictly positive.
    SharedEnvironment iron = make_env(1912, 1800);
    assert(DPFork::identify_map(&iron).cap_agents > 0);
    SharedEnvironment fulfill = make_env(140, 500);
    // fulfill ships cap=6000 (2026-07-02 density throttle) — inert below
    // teamSize 6000 via the cap_requires_custom(cap, num_agents) seal.
    assert(DPFork::identify_map(&fulfill).cap_agents == 6000);
}

// EXPERIMENTAL-FLAG REGRESSION LOCK (2026-06-29). Beyond the per-flag tests
// above, pin the remaining MapConfig flags so a future edit cannot silently
// flip an unvalidated mechanism ON (or turn a shipped one OFF) on any map:
//   lanes      -- the +90% fulfill lever (lane_field.h:161 map_default()=cfg.lanes);
//                 ON only on fulfill, OFF everywhere else.
//   fw         -- the Frank-Wolfe iteration; ON on every map EXCEPT orz
//                 (2026-07-21: orz fw on/off 3000t 6-seed A/B CI includes 0 =
//                 FW neutral there; the freed budget ships as parallel
//                 best-of-24 restart racing — see test_orz_racing_pins. The
//                 historic FW-off -24% receipt was measured on OTHER maps and
//                 still locks them.)
//   crisscross/orient/cong_w/idle_dwell -- unvalidated experimental
//                 mechanisms, OFF/0 on every map (env gate is the only lever).
//   restarts   -- OFF everywhere except the orz racing recipe above.
static void expect_experimental(int rows, int cols, bool lanes_on,
                                const char* map_name = "",
                                int lanes_penalty = 0,
                                bool fw_on = true,
                                bool restarts_on = false) {
    SharedEnvironment env = make_env(rows, cols, map_name);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.lanes == lanes_on);   // fulfill + maze
    assert(cfg.lanes_penalty == lanes_penalty);  // maze pins the soft dose 10
    assert(cfg.fw == fw_on);         // FW on everywhere but orz (see above)
    assert(cfg.crisscross == false);
    assert(cfg.orient == false);
    assert(cfg.restarts == restarts_on);
    assert(cfg.cong_w == 0);
    assert(cfg.idle_dwell == false);
}

static void test_experimental_flags_locked() {
    expect_experimental(140, 500, true);                        // fulfill: lanes ON (penalty default 100)
    expect_experimental(32, 32, true, "", 10);                  // maze: lanes ON, soft dose 10
    expect_experimental(64, 64, false, "room-64-64-16.map");    // room
    expect_experimental(64, 64, false, "random-64-64-10.map");  // random
    expect_experimental(64, 64, false);                         // random-or-room fallback
    expect_experimental(256, 256, false);                       // boston
    expect_experimental(656, 1491, false, "", 0,
                        /*fw_on=*/false, /*restarts_on=*/true);  // orz racing recipe
    expect_experimental(1912, 1800, false);                     // iron
    expect_experimental(1800, 1912, false);                     // iron (transposed)
    expect_experimental(7, 9, false);                           // unknown fallback
}

// orz racing recipe (2026-07-21 receipts): FW removed (3000t 6-seed fw on/off
// A/B CI includes 0 = FW neutral on orz) and the freed budget spent on
// parallel best-of-24 restart racing (readonly-h fix; 3000t 5-pair A/B vs the
// fw=on baseline: mean +8.2 tasks for base, 95% CI [-4.2,+20.6] includes 0 =
// score-neutral, at 6.1-core / 4x-faster planning). Pinned on the orz
// signature ONLY; every other map keeps restarts OFF.
static void expect_racing_pins(int rows, int cols, bool fw, bool restarts,
                               bool restarts_par, int restarts_k) {
    SharedEnvironment env = make_env(rows, cols);
    const DPFork::MapConfig cfg = DPFork::identify_map(&env);
    assert(cfg.fw == fw);
    assert(cfg.restarts == restarts);
    assert(cfg.restarts_par == restarts_par);
    assert(cfg.restarts_k == restarts_k);
}

static void test_orz_racing_pins() {
    expect_racing_pins(656, 1491, false, true, true, 256);  // orz: the recipe
    expect_racing_pins(1912, 1800, true, false, false, 0);  // iron untouched
    expect_racing_pins(140, 500, true, false, false, 0);    // fulfill untouched
    expect_racing_pins(7, 9, true, false, false, 0);        // unknown: defaults
}

int main() {
    test_sa_map_defaults();
    test_orz_racing_pins();
    test_local_phi_pin();
    test_experimental_flags_locked();
    test_room_random_split();
    test_door_detour_room_default();
    test_caps();
    test_fraction_cap();
    test_epibt_probe_pin();
    test_static_guide_pin();
    test_alt_fallback_pin();
    test_deadline_guide_order_gate();
    test_rot_rank_gate();
    test_turn_w_map_defaults();
    test_fw_ms_map_defaults();
    test_fw_replan_cap_map_defaults();
    test_guide_share_map_defaults();
    test_guide_admit_fill_map_defaults();
    test_global_assign_map_defaults();
    test_guide_par_map_defaults();
    test_guidance_mode_selector();
    test_live_guidance_mode_wiring();
    test_portal_reseed_gate();
    test_anneal_replay_fidelity_knobs();
    test_anytime_strategy_selector();
    test_no_warehouse_sortation_alias();
    test_dimension_dispatch_edges();
    test_caps_uncapped_and_invariant();
    return 0;
}

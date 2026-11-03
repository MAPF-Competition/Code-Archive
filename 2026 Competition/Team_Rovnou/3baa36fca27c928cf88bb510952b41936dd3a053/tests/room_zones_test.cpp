// Unit tests for DPFork::RoomZones — room labeling + door-crossing table that
// backs the LORR_ZONE affinity assignment cost (see docs/ROOM_ZONE_PLAN.md).
//
// Run modes mirror alt_tristate_test: the pure geometry (build/zones/doors/
// crossings) is env-independent and checked in every run; the env-gated
// penalty arithmetic is checked under `on` (LORR_ZONE=affinity) and `off`.
//
//   g++ -std=c++17 -O2 -I src/dp_fork tests/room_zones_test.cpp -o /tmp/rz && \
//     /tmp/rz off && LORR_ZONE=affinity LORR_ZONE_LAMBDA=32 /tmp/rz on
//
// The final golden block pins Phase 0's measured room-64-64-16 structure
// (15 zones, 42 doors) when the map file is reachable from the repo root.

#include "room_zones.h"

#include <cassert>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using DPFork::RoomZones;

namespace {

// Build the 3-room fixture: three 3-wide x 5-tall rooms in a row, separated by
// 1-wide vertical walls, each wall pierced by a single 1-wide door at row 3.
//
//   cols 0..12, rows 0..6.  '@'=wall(1), '.'=free(0).
//   vertical walls at col 4 and col 8; doors at (3,4) and (3,8).
struct Fixture {
    int rows = 7, cols = 13;
    std::vector<int> map;
    int a_cell, b_cell, c_cell, a_cell2;  // representative room cells
};

Fixture make_three_rooms() {
    Fixture f;
    f.map.assign(f.rows * f.cols, 1);  // start all wall
    auto set_free = [&](int r, int c) { f.map[r * f.cols + c] = 0; };
    // rooms: cols 1-3, 5-7, 9-11; rows 1-5
    for (int r = 1; r <= 5; ++r) {
        for (int c = 1; c <= 3; ++c) set_free(r, c);
        for (int c = 5; c <= 7; ++c) set_free(r, c);
        for (int c = 9; c <= 11; ++c) set_free(r, c);
    }
    set_free(3, 4);  // door A<->B
    set_free(3, 8);  // door B<->C
    f.a_cell = 1 * f.cols + 2;   // room A
    f.a_cell2 = 5 * f.cols + 3;  // room A, different cell
    f.b_cell = 1 * f.cols + 6;   // room B
    f.c_cell = 1 * f.cols + 10;  // room C
    return f;
}

void test_three_rooms() {
    Fixture f = make_three_rooms();
    RoomZones z;
    z.build(f.rows, f.cols, f.map);

    assert(z.built());
    assert(z.num_zones() == 3);
    assert(z.num_doors() == 2);

    const int za = z.zone_of(f.a_cell);
    const int zb = z.zone_of(f.b_cell);
    const int zc = z.zone_of(f.c_cell);
    assert(za >= 0 && zb >= 0 && zc >= 0);
    assert(za != zb && zb != zc && za != zc);
    assert(z.zone_of(f.a_cell2) == za);  // same room, same zone

    // door hops on the room graph A-B-C
    assert(z.crossings(f.a_cell, f.a_cell2) == 0);
    assert(z.crossings(f.a_cell, f.b_cell) == 1);
    assert(z.crossings(f.b_cell, f.c_cell) == 1);
    assert(z.crossings(f.a_cell, f.c_cell) == 2);
    // symmetry
    assert(z.crossings(f.c_cell, f.a_cell) == 2);

    // near_door: the door cell and its walkable neighbours are "near a door";
    // interior room cells far from any door are not. This is the set the
    // door-wait penalty keys on (do not let agents stall at the chokepoint).
    const int door_ab = 3 * f.cols + 4;  // (3,4)
    const int door_bc = 3 * f.cols + 8;  // (3,8)
    assert(z.near_door(door_ab));
    assert(z.near_door(door_bc));
    assert(z.near_door(3 * f.cols + 3));  // (3,3) room A, adjacent to door_ab
    assert(z.near_door(3 * f.cols + 5));  // (3,5) room B, adjacent to door_ab
    assert(z.near_door(3 * f.cols + 7));  // (3,7) room B, adjacent to door_bc
    assert(z.near_door(3 * f.cols + 9));  // (3,9) room C, adjacent to door_bc
    assert(!z.near_door(f.a_cell));       // (1,2) interior, far from any door
    assert(!z.near_door(5 * f.cols + 10)); // (5,10) room C interior
    assert(!z.near_door(-1));             // out of range → false, never crashes

    // is_door: ONLY the door cells themselves (the door-rot scope=door set).
    // near_door = is_door ∪ mouths; the mouths must NOT be is_door.
    assert(z.is_door(door_ab));
    assert(z.is_door(door_bc));
    assert(z.door_cells() == std::vector<int>({door_ab, door_bc}));
    assert(!z.is_door(3 * f.cols + 3));   // (3,3) is a mouth, not a door
    assert(!z.is_door(3 * f.cols + 5));   // (3,5) is a mouth, not a door
    assert(!z.is_door(f.a_cell));         // interior
    assert(!z.is_door(-1));               // out of range → false
    std::cout << "  three_rooms: zones=3 doors=2 crossings near_door/is_door OK\n";
}

void test_open_map_is_inert() {
    // A fully-open 8x8 rectangle has no 1-wide passages: one zone, zero doors,
    // every crossing 0 → the mechanism is inert on open maps by construction.
    const int rows = 8, cols = 8;
    std::vector<int> map(rows * cols, 0);
    RoomZones z;
    z.build(rows, cols, map);
    assert(z.built());
    assert(z.num_zones() == 1);
    assert(z.num_doors() == 0);
    assert(z.crossings(0, rows * cols - 1) == 0);
    assert(z.crossings(9, 27) == 0);
    std::cout << "  open_map: zones=1 doors=0 all-crossings-0 OK\n";
}

void test_degenerate_inputs() {
    RoomZones z;
    std::vector<int> empty;
    z.build(0, 0, empty);          // degenerate → inert
    assert(z.built());
    assert(z.crossings(0, 5) == 0);
    RoomZones z2;
    std::vector<int> mism(10, 0);
    z2.build(3, 3, mism);          // size mismatch → inert
    assert(z2.crossings(0, 8) == 0);
    std::cout << "  degenerate: inert (crossings 0) OK\n";
}

void test_penalty_gate(bool expect_on) {
    Fixture f = make_three_rooms();
    RoomZones z;
    z.build(f.rows, f.cols, f.map);

    const long long p_cross = z.approach_penalty(f.a_cell, f.c_cell);  // 2 hops
    const long long p_intra = z.approach_penalty(f.a_cell, f.a_cell2);  // 0 hops

    if (expect_on) {
        assert(RoomZones::enabled());
        const long long lam = RoomZones::lambda();
        assert(p_cross == lam * 2);
        assert(p_intra == 0);
        std::cout << "  penalty(on): lambda=" << lam
                  << " cross=" << p_cross << " intra=0 OK\n";
    } else {
        assert(!RoomZones::enabled());
        assert(p_cross == 0);  // OFF path is byte-identical (no penalty)
        assert(p_intra == 0);
        std::cout << "  penalty(off): all 0 (OFF byte-identical) OK\n";
    }

    // counters measure committed assignments regardless of gate
    z.note_assignment(f.a_cell, f.a_cell2);  // intra
    z.note_assignment(f.a_cell, f.c_cell);   // cross (2 hops)
    z.log_heartbeat(0);
}

// The door-wait gate is three-state like idle_dwell/local_phi: an explicit
// LORR_DOOR_WAIT env wins, otherwise the per-map pin (room only) decides, else
// OFF. Weight defaults to a heavy 1000 (LORR_DOOR_WAIT_W override).
void test_door_wait_gate(const std::string& mode) {
    assert(RoomZones::door_wait_w() == 1000);  // heavy default, unset in tests
    if (mode == "dw") {
        // this invocation sets LORR_DOOR_WAIT=on → env force-on wins
        assert(RoomZones::door_wait_enabled());
        std::cout << "  door_wait(dw): env force-on OK\n";
    } else {
        // LORR_DOOR_WAIT unset here → the gate follows the per-map pin
        RoomZones::door_wait_map_default() = false;
        assert(!RoomZones::door_wait_enabled());
        RoomZones::door_wait_map_default() = true;
        assert(RoomZones::door_wait_enabled());  // room pin drives it ON
        RoomZones::door_wait_map_default() = false;  // restore inert default
        std::cout << "  door_wait(pin): map-default drives gate, default OFF OK\n";
    }
}

// The door-rot gate (penalize rotation on door/mouth cells) is three-state like
// door_wait. Weight defaults to 12 (LORR_DOOR_ROT_W); scope defaults to mouth.
void test_door_rot_gate(const std::string& mode) {
    assert(RoomZones::door_rot_w() == 12);  // default, unset in tests
    // scope=mouth is the Phase 0 selection (door-scope failed the ceiling gate)
    assert(RoomZones::door_rot_scope_mouth());  // default true (mouth)
    if (mode == "dr") {
        // this invocation sets LORR_DOOR_ROT=on → env force-on wins
        assert(RoomZones::door_rot_enabled());
        std::cout << "  door_rot(dr): env force-on OK\n";
    } else {
        RoomZones::door_rot_map_default() = false;
        assert(!RoomZones::door_rot_enabled());
        RoomZones::door_rot_map_default() = true;
        assert(RoomZones::door_rot_enabled());  // room pin drives it ON
        RoomZones::door_rot_map_default() = false;  // restore inert default
        std::cout << "  door_rot(pin): map-default drives gate, default OFF OK\n";
    }
}

// Golden: pin the measured room-64-64-16 structure when the map is reachable.
void test_room_map_golden() {
    const char* path =
        "example_problems/room.domain/maps/room-64-64-16.map";
    std::ifstream in(path);
    if (!in.is_open()) {
        std::cout << "  room_golden: SKIP (map not reachable from cwd)\n";
        return;
    }
    std::string line;
    std::getline(in, line);              // type octile
    std::getline(in, line);              // height H
    int H = std::stoi(line.substr(line.find(' ') + 1));
    std::getline(in, line);              // width W
    int W = std::stoi(line.substr(line.find(' ') + 1));
    std::getline(in, line);              // map
    std::vector<int> map(H * W, 1);
    for (int r = 0; r < H; ++r) {
        std::getline(in, line);
        for (int c = 0; c < W && c < static_cast<int>(line.size()); ++c)
            map[r * W + c] = (line[c] == '.') ? 0 : 1;
    }
    RoomZones z;
    z.build(H, W, map);
    std::cout << "  room_golden: zones=" << z.num_zones()
              << " doors=" << z.num_doors() << " (expect 15 / 42)\n";
    assert(z.num_zones() == 15);
    assert(z.num_doors() == 42);
    std::cout << "  room_golden: 15 zones / 42 doors OK\n";
}

}  // namespace

int main(int argc, char** argv) {
    const std::string mode = (argc > 1) ? argv[1] : "off";
    const bool expect_on = (mode == "on");

    test_three_rooms();
    test_open_map_is_inert();
    test_degenerate_inputs();
    test_penalty_gate(expect_on);
    test_door_wait_gate(mode);
    test_door_rot_gate(mode);
    test_room_map_golden();

    std::cout << "room_zones_test: ALL PASSED (" << mode << ")\n";
    return 0;
}

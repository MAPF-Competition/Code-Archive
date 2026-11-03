#pragma once
// Canonical orientation vocabulary: east=0, south=1, west=2, north=3. The turn
// arithmetic and forward move offsets are shared by the route search, the
// oriented topology, and the physics mirror so the fleet cannot disagree about
// which way a robot faces or which cell "forward" is.
namespace atlas {

inline constexpr int kEast = 0;
inline constexpr int kSouth = 1;
inline constexpr int kWest = 2;
inline constexpr int kNorth = 3;
inline constexpr int kOrientationCount = 4;

constexpr bool is_orientation(int o) { return o >= 0 && o < kOrientationCount; }

// CR turns clockwise: east->south->west->north->east, i.e. (o+1) mod 4.
constexpr int turn_cw(int o) { return (o + 1) % kOrientationCount; }

// CCR turns counter-clockwise. The protected simulator computes (o-1)%4 in
// signed arithmetic and then PATCHES the -1 result to 3 rather than using a
// non-negative modulo; we reproduce that exact result. For o in 0..3 this equals
// (o+3)%4 -- turns_all_orientations() in action_state_test.cpp PROVES the
// equivalence with a test rather than asserting it here in prose:
//   o=0: signed (0-1)%4 = -1 -> patched 3 ;  (0+3)%4 = 3
//   o=1:        (1-1)%4 =  0            ;  (1+3)%4 = 0
//   o=2:        (2-1)%4 =  1            ;  (2+3)%4 = 1
//   o=3:        (3-1)%4 =  2            ;  (3+3)%4 = 2
constexpr int turn_ccw(int o) {
    int r = (o - 1) % kOrientationCount;
    if (r == -1) r = kNorth;  // the simulator's -1 -> 3 patch, mirrored exactly
    return r;
}

// Row-major linear-index offset for a forward move, matching the simulator's
// moves[] = {1, cols, -1, -cols}. cols is the grid width.
constexpr int forward_delta(int o, int cols) {
    switch (o) {
        case kEast: return 1;
        case kSouth: return cols;
        case kWest: return -1;
        case kNorth: return -cols;
        default: return 0;
    }
}

// A forward move is legal only when it stays on the grid AND does not wrap a row.
// East from the final column and west from the first column keep the linear
// index in range but silently jump to the adjacent row, so both are rejected
// here even though `cell + forward_delta` is still a valid vector index. North
// from the first row and south from the final row leave the index range and are
// rejected too.
constexpr bool forward_legal(int cell, int o, int rows, int cols) {
    const int row = cell / cols;
    const int col = cell % cols;
    switch (o) {
        case kEast: return col + 1 < cols;
        case kSouth: return row + 1 < rows;
        case kWest: return col - 1 >= 0;
        case kNorth: return row - 1 >= 0;
        default: return false;
    }
}

}  // namespace atlas

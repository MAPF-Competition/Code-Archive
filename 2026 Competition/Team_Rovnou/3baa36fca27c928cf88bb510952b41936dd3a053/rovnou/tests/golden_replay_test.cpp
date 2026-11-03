#include <cassert>
#include <string>

#include "harness/replay.h"

int main(int argc, char** argv) {
    const std::string golden_path =
        argc == 2 ? argv[1] : "tests/golden/corridor_replay.txt";
    assert(rovnou::test::golden_replay_matches(golden_path));
    return 0;
}

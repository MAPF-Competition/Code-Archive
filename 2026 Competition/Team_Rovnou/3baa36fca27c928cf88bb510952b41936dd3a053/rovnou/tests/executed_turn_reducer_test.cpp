#include <cassert>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>

#include <unistd.h>

#define main guide_turn_reducer_main
#include "../../tools/replayer/guide_turn_main.cpp"
#undef main

static std::string read_file(const std::string& path) {
    std::ifstream input(path);
    assert(input);
    return {std::istreambuf_iterator<char>(input),
            std::istreambuf_iterator<char>()};
}

int main() {
    std::string detail =
        "/tmp/lorr_executed_turn_reducer_" +
        std::to_string(static_cast<long long>(getpid())) + ".csv";
    std::string trace = "tests/fixtures/executed_turn_trace.jsonl";
    std::string map = "tests/fixtures/guide_turn_open_3x3.map";
    std::string limit = "16";
    char program[] = "guide_turn_probe";
    char* argv[] = {program, trace.data(), map.data(), detail.data(),
                    limit.data()};

    assert(guide_turn_reducer_main(5, argv) == 0);
    const std::string turns = read_file(detail + ".turns.csv");
    assert(turns.find("avoidable_equal_h") != std::string::npos);
    assert(turns.find(",7,4,0,1,avoidable_equal_h,7,2,1,0,10,1") !=
           std::string::npos);

    std::remove(detail.c_str());
    std::remove((detail + ".turns.csv").c_str());
    return 0;
}

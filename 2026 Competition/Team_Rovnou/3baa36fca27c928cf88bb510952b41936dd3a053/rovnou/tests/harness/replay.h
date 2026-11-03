#pragma once
#include <fstream>
#include <sstream>
#include <string>

#include "arena.h"

namespace rovnou::test {

inline std::string read_text_file(const std::string& path) {
    std::ifstream in(path);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

inline bool golden_replay_matches(const std::string& golden_path) {
    const std::string expected = read_text_file(golden_path);
    const std::string actual = run_action_log(make_corridor_episode(), 12);
    return expected == actual;
}

}  // namespace rovnou::test

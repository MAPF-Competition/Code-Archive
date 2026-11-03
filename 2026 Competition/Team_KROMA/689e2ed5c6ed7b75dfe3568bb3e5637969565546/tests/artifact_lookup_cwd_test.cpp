#include <filesystem>
#include <iostream>

#include "dh_table.h"
#include "fw_config.h"

namespace fs = std::filesystem;

namespace {
int failures = 0;

void check(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << message << std::endl;
        failures++;
    }
}
} // namespace

int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::cerr << "usage: artifact_lookup_cwd_test <repo-root>" << std::endl;
        return 2;
    }

    const fs::path repo_root = fs::absolute(argv[1]);
    const fs::path parent = repo_root.parent_path();
    fs::current_path(parent);

    auto& fw = DefaultPlanner::FWConfig::instance();
    fw.try_load();
    check(fw.ready(), "expected FW config to load when cwd is outside repo root");
    check(fw.ratio_for("scene_mp_2p_01.map") == 0.2,
          "expected scene_mp_2p_01 FW ratio from bundled config");

    auto& dh = DefaultPlanner::DHTable::instance();
    dh.try_load("random-64-64-10.map");
    check(dh.ready(), "expected DH table to load when cwd is outside repo root");
    check(dh.num_pivots() == 40, "expected random-64-64-10 DH pivot count");
    check(dh.num_cells() == 64 * 64, "expected random-64-64-10 DH cell count");

    if (failures != 0)
    {
        return 1;
    }

    std::cout << "artifact_lookup_cwd test passed" << std::endl;
    return 0;
}

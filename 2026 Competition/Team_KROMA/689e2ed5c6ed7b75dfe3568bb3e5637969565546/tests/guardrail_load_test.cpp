#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "guardrail.h"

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

SharedEnvironment unit_env()
{
    SharedEnvironment env;
    env.rows = 2;
    env.cols = 3;
    env.map_name = "unit-grid.map";
    env.map = {
        0, 0, 1,
        0, 0, 0,
    };
    return env;
}
} // namespace

int main()
{
    SharedEnvironment env = unit_env();
    const std::string hash = DefaultPlanner::Guardrail::grid_sha256(env);
    check(hash == "3682114055d6f15cf30494e8c56f2d4385159daaa9f8f530fb5e8ef8e1ded31a",
          "expected canonical binary traversability SHA-256");

    const fs::path dir = fs::temp_directory_path() / "lorr_guardrail_load_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    const fs::path file = dir / "unit-grid.guardrail.json";
    {
        std::ofstream out(file);
        out << "{\n"
            << "  \"version\": 1,\n"
            << "  \"map\": \"unit-grid.map\",\n"
            << "  \"rows\": 2,\n"
            << "  \"cols\": 3,\n"
            << "  \"grid_sha256\": \"" << hash << "\",\n"
            << "  \"directions\": [\"E\", \"S\", \"W\", \"N\"],\n"
            << "  \"coordinate_display\": \"x_y_col_row\",\n"
            << "  \"encoding\": \"row_hex_masks\",\n"
            << "  \"masks\": [\"13f\", \"084\"]\n"
            << "}\n";
    }

    auto& g = DefaultPlanner::Guardrail::instance();
    g.reset_for_tests();
    g.load_from_file_for_tests(file, env);

    check(g.ready(), "expected guardrail to load");
    check(g.blocked_edges() == 5, "expected obstacle cell mask to be ignored");
    check(g.mask_at(0) == 0x1, "expected cell 0 E mask");
    check(g.mask_at(1) == 0x3, "expected cell 1 E+S mask");
    check(g.mask_at(2) == 0x0, "expected obstacle cell mask cleared");
    check(g.blocks_direction(0, 0), "expected E blocked from cell 0");
    check(!g.blocks_direction(0, 2), "expected W not blocked from cell 0");

    g.reset_for_tests();
    fs::remove_all(dir);

    if (failures != 0) return 1;
    std::cout << "guardrail_load test passed" << std::endl;
    return 0;
}

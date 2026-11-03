#include <cassert>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static std::string read_all(const fs::path& path) {
    std::ifstream in(path);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

static bool contains_forbidden_getenv(const fs::path& path,
                                      const std::string& text) {
    if (path.filename() == "episode_config.h") return false;
    return text.find("getenv(") != std::string::npos ||
           text.find("std::getenv") != std::string::npos;
}

static void test_hot_path_guard_sources() {
    const std::vector<fs::path> roots = {
        "core", "static", "slow", "mid", "fast", "exec", "telemetry",
        "adapters"};

    for (const fs::path& root : roots) {
        for (const fs::directory_entry& entry :
             fs::recursive_directory_iterator(root)) {
            if (!entry.is_regular_file()) continue;
            const fs::path path = entry.path();
            if (path.extension() != ".h" && path.extension() != ".cpp") continue;
            const std::string text = read_all(path);
            assert(!contains_forbidden_getenv(path, text));
            assert(text.find("random_device") == std::string::npos);
            assert(text.find("rand(") == std::string::npos);
        }
    }
}

int main() {
    test_hot_path_guard_sources();
    return 0;
}

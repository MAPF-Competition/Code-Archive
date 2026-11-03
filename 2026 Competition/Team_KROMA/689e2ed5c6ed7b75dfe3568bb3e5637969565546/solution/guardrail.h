#pragma once

#include "SharedEnv.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace DefaultPlanner {

class Guardrail {
public:
    static Guardrail& instance();

    void try_load(const SharedEnvironment* env);
    void load_from_file_for_tests(const std::filesystem::path& path,
                                  const SharedEnvironment& env);
    void set_masks_for_tests(const SharedEnvironment& env,
                             const std::vector<uint8_t>& masks);
    void reset_for_tests();

    bool ready() const { return ready_; }
    int blocked_edges() const { return blocked_edges_; }
    uint8_t mask_at(int loc) const;
    bool blocks_direction(int loc, int direction) const;
    bool blocks_move(int loc, int loc2, const SharedEnvironment* env) const;

    static std::string map_key(const std::string& map_name);
    static std::string grid_sha256(const SharedEnvironment& env);

private:
    Guardrail() = default;

    void load_from_file(const std::filesystem::path& path,
                        const SharedEnvironment& env);
    void commit_masks(const SharedEnvironment& env,
                      std::vector<uint8_t> masks,
                      const std::string& source);

    bool ready_ = false;
    int rows_ = 0;
    int cols_ = 0;
    int blocked_edges_ = 0;
    std::string map_key_;
    std::string source_;
    std::vector<uint8_t> masks_;
};

} // namespace DefaultPlanner

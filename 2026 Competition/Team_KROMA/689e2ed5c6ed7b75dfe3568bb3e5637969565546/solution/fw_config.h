#pragma once

#include <string>
#include <unordered_map>

namespace DefaultPlanner {

class FWConfig {
public:
    static FWConfig& instance();
    void try_load();                                          // idempotent; safe to call repeatedly
    double ratio_for(const std::string& map_name) const;     // returns default_ratio if key missing
    double default_ratio() const { return default_; }
    bool ready() const { return ready_; }

private:
    FWConfig() = default;
    bool ready_ = false;
    double default_ = 0.1;
    std::unordered_map<std::string, double> ratios_;
};

}  // namespace DefaultPlanner

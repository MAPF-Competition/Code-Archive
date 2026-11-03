#include "Profile.h"

#include <cstdlib>
#include <algorithm>
#include <atomic>
#include <fstream>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "nlohmann/json.hpp"

namespace RuntimeProfile {
namespace {

struct ScopeStat
{
    std::int64_t calls = 0;
    std::int64_t total_ns = 0;
    std::int64_t max_ns = 0;
};

struct CounterStat
{
    std::int64_t total = 0;
};

std::mutex profile_mutex;
std::unordered_map<std::string, ScopeStat> scope_stats;
std::unordered_map<std::string, CounterStat> counter_stats;
std::string output_path;
std::atomic<bool> atexit_registered = false;

double ns_to_ms(std::int64_t ns)
{
    return static_cast<double>(ns) / 1000000.0;
}

void ensure_initialized()
{
    std::lock_guard<std::mutex> lock(profile_mutex);
    if (!output_path.empty())
        return;

    const char* env_output = std::getenv("LORR_PROFILE_OUTPUT");
    if (env_output != nullptr)
    {
        output_path = env_output;
    }
}

} // namespace

ScopeTimer::ScopeTimer(const char* name) : name_(name)
{
    active_ = enabled();
    if (active_)
    {
        start_ = std::chrono::steady_clock::now();
    }
}

ScopeTimer::~ScopeTimer()
{
    if (!active_)
        return;
    add_duration(name_, std::chrono::steady_clock::now() - start_);
}

void configure_output_path(const std::string& path)
{
    {
        std::lock_guard<std::mutex> lock(profile_mutex);
        output_path = path;
    }
    if (!path.empty() && !atexit_registered.exchange(true))
    {
        std::atexit(RuntimeProfile::maybe_write);
    }
}

bool enabled()
{
    ensure_initialized();
    std::lock_guard<std::mutex> lock(profile_mutex);
    if (!output_path.empty() && !atexit_registered.exchange(true))
    {
        std::atexit(RuntimeProfile::maybe_write);
    }
    return !output_path.empty();
}

void add_counter(const char* name, std::int64_t delta)
{
    if (!enabled())
        return;

    std::lock_guard<std::mutex> lock(profile_mutex);
    counter_stats[name].total += delta;
}

void add_value(const char* name, std::int64_t delta)
{
    add_counter(name, delta);
}

void add_duration(const char* name, std::chrono::nanoseconds elapsed)
{
    if (!enabled())
        return;

    std::lock_guard<std::mutex> lock(profile_mutex);
    ScopeStat& stat = scope_stats[name];
    const std::int64_t elapsed_ns = elapsed.count();
    stat.calls += 1;
    stat.total_ns += elapsed_ns;
    stat.max_ns = std::max(stat.max_ns, elapsed_ns);
}

void write_to_path(const std::string& path)
{
    if (path.empty())
        return;

    nlohmann::ordered_json root;
    {
        std::lock_guard<std::mutex> lock(profile_mutex);

        std::vector<std::pair<std::string, ScopeStat>> scopes(scope_stats.begin(), scope_stats.end());
        std::sort(scopes.begin(), scopes.end(), [](const auto& lhs, const auto& rhs) {
            if (lhs.second.total_ns != rhs.second.total_ns)
                return lhs.second.total_ns > rhs.second.total_ns;
            return lhs.first < rhs.first;
        });

        std::vector<std::pair<std::string, CounterStat>> counters(
            counter_stats.begin(), counter_stats.end());
        std::sort(counters.begin(), counters.end(), [](const auto& lhs, const auto& rhs) {
            if (lhs.second.total != rhs.second.total)
                return lhs.second.total > rhs.second.total;
            return lhs.first < rhs.first;
        });

        root["enabled"] = true;
        root["scopes"] = nlohmann::ordered_json::array();
        for (const auto& [name, stat] : scopes)
        {
            nlohmann::ordered_json item;
            item["name"] = name;
            item["calls"] = stat.calls;
            item["total_ns"] = stat.total_ns;
            item["total_ms"] = ns_to_ms(stat.total_ns);
            item["avg_ns"] = stat.calls == 0 ? 0 : stat.total_ns / stat.calls;
            item["avg_ms"] = stat.calls == 0 ? 0.0 : ns_to_ms(stat.total_ns) / stat.calls;
            item["max_ns"] = stat.max_ns;
            item["max_ms"] = ns_to_ms(stat.max_ns);
            root["scopes"].push_back(item);
        }

        root["counters"] = nlohmann::ordered_json::array();
        for (const auto& [name, stat] : counters)
        {
            nlohmann::ordered_json item;
            item["name"] = name;
            item["total"] = stat.total;
            root["counters"].push_back(item);
        }
    }

    std::ofstream ofs(path);
    ofs << root.dump(2) << std::endl;
}

void maybe_write()
{
    std::string path;
    {
        std::lock_guard<std::mutex> lock(profile_mutex);
        path = output_path;
    }
    write_to_path(path);
}

} // namespace RuntimeProfile

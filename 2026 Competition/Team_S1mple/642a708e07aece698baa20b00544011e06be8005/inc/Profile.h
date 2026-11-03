#pragma once

#include <chrono>
#include <cstdint>
#include <string>

namespace RuntimeProfile {

class ScopeTimer
{
public:
    explicit ScopeTimer(const char* name);
    ~ScopeTimer();

    ScopeTimer(const ScopeTimer&) = delete;
    ScopeTimer& operator=(const ScopeTimer&) = delete;

private:
    const char* name_;
    bool active_ = false;
    std::chrono::steady_clock::time_point start_;
};

void configure_output_path(const std::string& path);
bool enabled();
void add_counter(const char* name, std::int64_t delta = 1);
void add_value(const char* name, std::int64_t delta);
void add_duration(const char* name, std::chrono::nanoseconds elapsed);
void write_to_path(const std::string& path);
void maybe_write();

} // namespace RuntimeProfile

#define LORR_PROFILE_SCOPE(name) ::RuntimeProfile::ScopeTimer lorr_profile_scope_##__LINE__(name)
#define LORR_PROFILE_COUNT(name) ::RuntimeProfile::add_counter(name, 1)
#define LORR_PROFILE_ADD(name, delta) ::RuntimeProfile::add_value(name, delta)

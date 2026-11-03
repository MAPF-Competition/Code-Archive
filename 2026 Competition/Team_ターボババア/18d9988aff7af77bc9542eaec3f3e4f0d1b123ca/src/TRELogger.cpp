#include "TRELogger.h"
#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace fs = std::filesystem;

TRELogger::TRELogger()
    : start_time_(std::chrono::steady_clock::now())
{
    parse_level_from_env();
}

TRELogger::~TRELogger()
{
    if (level_ == Level::Off) return;
    write_summary();
    if (metrics_stream_.is_open()) metrics_stream_.close();
    if (events_stream_.is_open())  events_stream_.close();
}

void TRELogger::parse_level_from_env()
{
    const char* e = std::getenv("TRE_LOG");
    // default OFF: the evaluation server passes no env and forbids relative-path
    // file writes; logging is opt-in for local runs via TRE_LOG=summary|metrics
    if (!e) { level_ = Level::Off; return; }
    std::string v(e);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c){ return std::tolower(c); });
    if      (v == "off")      level_ = Level::Off;
    else if (v == "summary")  level_ = Level::Summary;
    else if (v == "metrics")  level_ = Level::Metrics;
    else if (v == "events")   level_ = Level::Events;
    else if (v == "verbose")  level_ = Level::Verbose;
    else                      level_ = Level::Summary;
}

void TRELogger::resolve_run_dir(const std::string& run_tag)
{
    const char* override_dir = std::getenv("TRE_LOG_DIR");
    if (override_dir && *override_dir)
    {
        run_dir_ = override_dir;
    }
    else
    {
        auto now = std::time(nullptr);
        std::tm tm_buf;
#ifdef _WIN32
        localtime_s(&tm_buf, &now);
#else
        localtime_r(&now, &tm_buf);
#endif
        std::ostringstream oss;
        oss << "logs/run-"
            << std::put_time(&tm_buf, "%Y%m%d-%H%M%S");
        if (!run_tag.empty()) oss << "-" << run_tag;
        run_dir_ = oss.str();
    }
    std::error_code ec;
    fs::create_directories(run_dir_, ec);
}

void TRELogger::configure(const std::string& run_tag,
                          int num_agents,
                          int simulation_ticks,
                          double delay_prob,
                          const std::string& executor_name,
                          const std::string& backend_name)
{
    num_agents_ = num_agents;
    simulation_ticks_ = simulation_ticks;

    if (level_ == Level::Off) return;

    resolve_run_dir(run_tag);

    config_["num_agents"] = num_agents;
    config_["simulation_ticks"] = simulation_ticks;
    config_["delay_prob"] = delay_prob;
    config_["executor"] = executor_name;
    config_["backend"] = backend_name;
    config_["tag"] = run_tag;

    auto now = std::time(nullptr);
    std::tm tm_buf;
#ifdef _WIN32
    localtime_s(&tm_buf, &now);
#else
    localtime_r(&now, &tm_buf);
#endif
    std::ostringstream oss;
    oss << std::put_time(&tm_buf, "%Y-%m-%dT%H:%M:%S");
    config_["start_time"] = oss.str();

    write_config();

    if (metrics_enabled())
    {
        metrics_stream_.open(run_dir_ + "/metrics.jsonl", std::ios::out | std::ios::trunc);
    }
    if (events_enabled())
    {
        events_stream_.open(run_dir_ + "/events.jsonl", std::ios::out | std::ios::trunc);
    }

    std::cout << "[TRELogger] run directory: " << run_dir_
              << " level=" << (int)level_
              << " executor=" << executor_name
              << " backend=" << backend_name
              << std::endl;
}

void TRELogger::write_config()
{
    std::ofstream f(run_dir_ + "/config.json");
    f << std::setw(2) << config_;
}

void TRELogger::log_tick_metrics(int tick, nlohmann::json payload)
{
    if (!metrics_enabled() || !metrics_stream_.is_open()) return;
    payload["t"] = tick;
    metrics_stream_ << payload.dump() << "\n";
    // Keep summary current even if the process is killed via _exit (driver.cpp
    // calls _exit(0) at shutdown, so our destructor is not guaranteed to run).
    // Amortized: write once per N ticks and flush streams.
    const int kSummaryEveryNTicks = 200;
    if ((tick % kSummaryEveryNTicks) == 0)
    {
        metrics_stream_.flush();
        if (events_stream_.is_open()) events_stream_.flush();
        write_summary();
    }
}

void TRELogger::log_event(int tick, const std::string& event_type, nlohmann::json payload)
{
    if (!events_enabled() || !events_stream_.is_open()) return;
    payload["t"] = tick;
    payload["event"] = event_type;
    events_stream_ << payload.dump() << "\n";
}

void TRELogger::incr_counter(const std::string& key, long long amount)
{
    if (level_ == Level::Off) return;
    long long cur = 0;
    if (counters_.contains(key)) cur = counters_[key].get<long long>();
    counters_[key] = cur + amount;
}

void TRELogger::set_value(const std::string& key, nlohmann::json value)
{
    if (level_ == Level::Off) return;
    counters_[key] = std::move(value);
}

void TRELogger::record_latency_us(long long us)
{
    if (level_ == Level::Off) return;
    std::lock_guard<std::mutex> lk(mu_);
    latency_samples_.push_back(us);
}

void TRELogger::flush()
{
    if (metrics_stream_.is_open()) metrics_stream_.flush();
    if (events_stream_.is_open())  events_stream_.flush();
}

void TRELogger::write_summary_now()
{
    if (level_ == Level::Off) return;
    if (metrics_stream_.is_open()) metrics_stream_.flush();
    if (events_stream_.is_open())  events_stream_.flush();
    write_summary();
}

static long long percentile(std::vector<long long>& v, double p)
{
    if (v.empty()) return 0;
    size_t idx = static_cast<size_t>(std::min<double>(v.size() - 1, std::floor(p * (v.size() - 1))));
    std::nth_element(v.begin(), v.begin() + idx, v.end());
    return v[idx];
}

void TRELogger::write_summary()
{
    if (run_dir_.empty()) return;

    nlohmann::json s;
    s["config"] = config_;
    s["counters"] = counters_;

    // latency stats
    if (!latency_samples_.empty())
    {
        auto v = latency_samples_;  // copy for nth_element
        long long max_v = *std::max_element(v.begin(), v.end());
        long long min_v = *std::min_element(v.begin(), v.end());
        long long p50 = percentile(v, 0.50);
        long long p95 = percentile(v, 0.95);
        long long p99 = percentile(v, 0.99);
        long long sum = 0;
        for (auto x : latency_samples_) sum += x;
        s["latency_next_command_us"] = {
            {"count", (long long)latency_samples_.size()},
            {"min", min_v},
            {"max", max_v},
            {"mean", (double)sum / latency_samples_.size()},
            {"p50", p50},
            {"p95", p95},
            {"p99", p99}
        };
    }

    auto end = std::chrono::steady_clock::now();
    long long wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end - start_time_).count();
    s["wall_time_ms"] = wall_ms;

    std::ofstream f(run_dir_ + "/summary.json");
    f << std::setw(2) << s;

    std::cout << "[TRELogger] summary written to " << run_dir_ << "/summary.json ("
              << (counters_.contains("tasks_completed") ? counters_["tasks_completed"].get<long long>() : 0)
              << " tasks, wall=" << wall_ms << "ms)"
              << std::endl;
}

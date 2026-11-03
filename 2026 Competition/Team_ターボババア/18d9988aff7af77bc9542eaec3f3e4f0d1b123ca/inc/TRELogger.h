#pragma once
#include <string>
#include <fstream>
#include <chrono>
#include <vector>
#include <sstream>
#include <mutex>
#include "nlohmann/json.hpp"

// Lightweight JSONL logger for TRExecutor metrics.
// Thread-unsafe by default (single writer assumed); opt into mutex if needed.
//
// Verbosity is controlled by environment variable TRE_LOG:
//   off     - no files written
//   summary - only summary.json at destruction (default)
//   metrics - + per-tick metrics.jsonl
//   events  - + events.jsonl
//   verbose - + agent_traces.jsonl
//
// Output directory is TRE_LOG_DIR or auto-generated logs/run-<timestamp>-<tag>/.
class TRELogger
{
public:
    enum class Level { Off, Summary, Metrics, Events, Verbose };

    TRELogger();
    ~TRELogger();

    // Configure once before simulate() runs. tag is appended to directory name.
    void configure(const std::string& run_tag,
                   int num_agents,
                   int simulation_ticks,
                   double delay_prob,
                   const std::string& executor_name,
                   const std::string& backend_name);

    // Append a per-tick metrics record. Caller builds the JSON object.
    void log_tick_metrics(int tick, nlohmann::json payload);

    // Append an event record.
    void log_event(int tick, const std::string& event_type, nlohmann::json payload);

    // Update aggregate counters that roll into summary.json.
    void incr_counter(const std::string& key, long long amount = 1);
    void set_value(const std::string& key, nlohmann::json value);

    // Record a latency sample (microseconds). Used to compute p50/p95/p99 at end.
    void record_latency_us(long long us);

    Level level() const { return level_; }
    bool active() const { return level_ != Level::Off; }
    bool metrics_enabled() const { return level_ >= Level::Metrics; }
    bool events_enabled() const { return level_ >= Level::Events; }

    const std::string& run_dir() const { return run_dir_; }

    // Force flush. Called periodically; safe to call often.
    void flush();

    // Rewrite summary.json from current counters + latency samples.
    // IMPORTANT: driver.cpp calls _exit(0) which skips destructors, so we rely on
    // periodic invocation of this during simulation to keep summary.json current.
    void write_summary_now();

private:
    void parse_level_from_env();
    void resolve_run_dir(const std::string& run_tag);
    void write_config();
    void write_summary();

    Level level_ = Level::Summary;
    std::string run_dir_;
    std::ofstream metrics_stream_;
    std::ofstream events_stream_;

    nlohmann::json summary_;
    nlohmann::json counters_;
    nlohmann::json config_;

    std::vector<long long> latency_samples_;
    std::mutex mu_;

    int num_agents_ = 0;
    int simulation_ticks_ = 0;
    std::chrono::steady_clock::time_point start_time_;
};

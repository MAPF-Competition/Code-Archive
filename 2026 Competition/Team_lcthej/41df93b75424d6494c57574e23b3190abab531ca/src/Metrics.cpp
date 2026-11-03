#include "Metrics.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>

namespace lorr_metrics {
namespace {

struct RuntimeCounter {
    long long count = 0;
    long long total_us = 0;
    long long max_us = 0;
};

std::mutex& metrics_mutex()
{
    static std::mutex mutex;
    return mutex;
}

std::unordered_map<std::string, RuntimeCounter>& runtime_counters()
{
    static std::unordered_map<std::string, RuntimeCounter> counters;
    return counters;
}

std::unordered_map<std::string, long long>& fallback_counters()
{
    static std::unordered_map<std::string, long long> counters;
    return counters;
}

bool truthy(const char* value)
{
    if (!value) return false;
    std::string v(value);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return v == "1" || v == "true" || v == "yes" || v == "on" || v == "y";
}

std::string json_escape(const std::string& value)
{
    std::ostringstream out;
    for (char ch : value) {
        switch (ch) {
            case '"': out << "\\\""; break;
            case '\\': out << "\\\\"; break;
            case '\b': out << "\\b"; break;
            case '\f': out << "\\f"; break;
            case '\n': out << "\\n"; break;
            case '\r': out << "\\r"; break;
            case '\t': out << "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(static_cast<unsigned char>(ch));
                } else {
                    out << ch;
                }
        }
    }
    return out.str();
}

std::string output_path()
{
    const char* configured = std::getenv("LORR_METRICS_PATH");
    if (configured && std::string(configured).size() > 0) return configured;
    return "lorr_metrics.jsonl";
}

int timestep(const SharedEnvironment* env)
{
    if (!env) return -1;
    if (env->system_timestep >= 0) return env->system_timestep;
    return env->curr_timestep;
}

bool should_emit(const SharedEnvironment* env, const char* event)
{
    if (!enabled()) return false;
    std::string ev = event ? event : "";
    if (ev == "initialize") return true;
    int step = timestep(env);
    int every = interval();
    if (step < 0) return true;
    return every <= 1 || (step % every) == 0;
}

long long completed_tasks(const SharedEnvironment* env)
{
    if (!env) return 0;
    long long count = 0;
    for (const auto& kv : env->task_pool) {
        if (kv.second.t_completed >= 0) ++count;
    }
    return count;
}

long long open_tasks(const SharedEnvironment* env)
{
    if (!env) return 0;
    long long count = 0;
    for (const auto& kv : env->task_pool) {
        const Task& task = kv.second;
        if (task.t_completed < 0 && task.idx_next_loc > 0) ++count;
    }
    return count;
}

long long delayed_agents(const SharedEnvironment* env)
{
    if (!env) return 0;
    long long count = 0;
    for (const State& state : env->system_states) {
        if (state.delay.inDelay) ++count;
    }
    return count;
}

void staged_summary(const SharedEnvironment* env, long long& empty_agents, long long& total_actions, double& mean_len)
{
    empty_agents = 0;
    total_actions = 0;
    mean_len = 0.0;
    if (!env || env->staged_actions.empty()) return;
    for (const auto& actions : env->staged_actions) {
        if (actions.empty()) ++empty_agents;
        total_actions += static_cast<long long>(actions.size());
    }
    mean_len = static_cast<double>(total_actions) / static_cast<double>(env->staged_actions.size());
}

void append_common(std::ostringstream& out, const char* component, const char* event, const SharedEnvironment* env)
{
    long long empty_staged = 0;
    long long staged_total = 0;
    double staged_mean = 0.0;
    staged_summary(env, empty_staged, staged_total, staged_mean);

    out << "\"component\":\"" << json_escape(component ? component : "unknown") << "\",";
    out << "\"event\":\"" << json_escape(event ? event : "unknown") << "\",";
    out << "\"timestep\":" << timestep(env) << ",";
    out << "\"curr_timestep\":" << (env ? env->curr_timestep : -1) << ",";
    out << "\"system_timestep\":" << (env ? env->system_timestep : -1) << ",";
    out << "\"num_agents\":" << (env ? env->num_of_agents : 0) << ",";
    out << "\"rows\":" << (env ? env->rows : 0) << ",";
    out << "\"cols\":" << (env ? env->cols : 0) << ",";
    out << "\"map_name\":\"" << json_escape(env ? env->map_name : "") << "\",";
    out << "\"completed_tasks\":" << completed_tasks(env) << ",";
    out << "\"open_tasks\":" << open_tasks(env) << ",";
    out << "\"new_tasks\":" << (env ? env->new_tasks.size() : 0) << ",";
    out << "\"new_freeagents\":" << (env ? env->new_freeagents.size() : 0) << ",";
    out << "\"delayed_agents\":" << delayed_agents(env) << ",";
    double staged_empty_rate = (env && !env->staged_actions.empty()) ? static_cast<double>(empty_staged) / static_cast<double>(env->staged_actions.size()) : 0.0;
    out << "\"staged_action_empty_agents\":" << empty_staged << ",";
    out << "\"staged_action_empty_rate\":" << staged_empty_rate << ",";
    out << "\"staged_action_total_actions\":" << staged_total << ",";
    out << "\"staged_action_mean_length\":" << staged_mean;
}

void write_line(const std::string& line)
{
    std::ofstream out(output_path(), std::ios::app);
    if (out.is_open()) out << line << '\n';
}

void emit(const char* component, const char* event, const SharedEnvironment* env, const std::map<std::string, std::string>& fields)
{
    if (!should_emit(env, event)) return;
    std::ostringstream out;
    out << "{";
    append_common(out, component, event, env);
    for (const auto& kv : fields) {
        out << ",\"" << json_escape(kv.first) << "\":" << kv.second;
    }
    out << "}";
    write_line(out.str());
}

std::string json_quoted(const std::string& value)
{
    return "\"" + json_escape(value) + "\"";
}

} // namespace

bool enabled()
{
    static const bool value = truthy(std::getenv("LORR_METRICS_ENABLE"));
    return value;
}

int interval()
{
    static const int value = []() {
        const char* raw = std::getenv("LORR_METRICS_INTERVAL");
        if (!raw) return 100;
        try {
            int parsed = std::stoi(raw);
            return std::max(1, parsed);
        } catch (...) {
            return 100;
        }
    }();
    return value;
}

ScopedTimer::ScopedTimer() : start_(enabled() ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{}) {}

long long ScopedTimer::elapsed_us() const
{
    if (!enabled()) return 0;
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start_).count();
}

void record_runtime(const char* component,
                    const char* event,
                    const SharedEnvironment* env,
                    long long elapsed_us,
                    bool used_default,
                    bool used_sillm,
                    bool used_sota,
                    bool fallback_to_default)
{
    if (!enabled()) return;
    std::string key = std::string(component ? component : "unknown") + ":" + (event ? event : "unknown");
    long long count = 0;
    long long total = 0;
    long long max_seen = 0;
    {
        std::lock_guard<std::mutex> lock(metrics_mutex());
        RuntimeCounter& counter = runtime_counters()[key];
        ++counter.count;
        counter.total_us += elapsed_us;
        counter.max_us = std::max(counter.max_us, elapsed_us);
        count = counter.count;
        total = counter.total_us;
        max_seen = counter.max_us;
    }
    emit(component, event, env, {
        {"elapsed_us", std::to_string(elapsed_us)},
        {"runtime_count", std::to_string(count)},
        {"runtime_total_us", std::to_string(total)},
        {"runtime_max_us", std::to_string(max_seen)},
        {"runtime_avg_us", count ? std::to_string(static_cast<double>(total) / static_cast<double>(count)) : "0"},
        {"used_default", used_default ? "true" : "false"},
        {"used_sillm", used_sillm ? "true" : "false"},
        {"used_sota", used_sota ? "true" : "false"},
        {"fallback_to_default", fallback_to_default ? "true" : "false"},
    });
}

void record_schedule(const char* component,
                     const char* event,
                     const SharedEnvironment* env,
                     const std::vector<int>& proposed_schedule)
{
    if (!enabled()) return;
    long long assigned = 0;
    long long invalid = 0;
    std::map<int, int> owners;
    for (int agent = 0; agent < static_cast<int>(proposed_schedule.size()); ++agent) {
        int task_id = proposed_schedule[agent];
        if (task_id < 0) continue;
        ++assigned;
        if (!env || env->task_pool.find(task_id) == env->task_pool.end()) {
            ++invalid;
            continue;
        }
        auto old = owners.find(task_id);
        if (old != owners.end() && old->second != agent) ++invalid;
        owners[task_id] = agent;
    }
    emit(component, event, env, {
        {"schedule_agents", std::to_string(proposed_schedule.size())},
        {"schedule_assigned_agents", std::to_string(assigned)},
        {"schedule_unassigned_agents", std::to_string(static_cast<long long>(proposed_schedule.size()) - assigned)},
        {"schedule_invalid_assignments_observed", std::to_string(invalid)},
    });
}

void record_plan(const char* component,
                 const char* event,
                 const SharedEnvironment* env,
                 const Plan& plan)
{
    if (!enabled()) return;
    long long empty = 0;
    long long total = 0;
    long long max_len = 0;
    for (const auto& actions : plan.actions) {
        if (actions.empty()) ++empty;
        total += static_cast<long long>(actions.size());
        max_len = std::max(max_len, static_cast<long long>(actions.size()));
    }
    double mean_len = plan.actions.empty() ? 0.0 : static_cast<double>(total) / static_cast<double>(plan.actions.size());
    emit(component, event, env, {
        {"plan_agents", std::to_string(plan.actions.size())},
        {"plan_empty_agents", std::to_string(empty)},
        {"plan_total_actions", std::to_string(total)},
        {"plan_mean_length", std::to_string(mean_len)},
        {"plan_max_length", std::to_string(max_len)},
    });
}

void record_process_new_plan(const char* component,
                             const char* event,
                             const SharedEnvironment* env,
                             const Plan& plan,
                             const std::vector<std::vector<Action>>& staged_actions,
                             std::size_t predicted_state_count)
{
    if (!enabled()) return;
    long long empty = 0;
    long long total = 0;
    long long max_len = 0;
    for (const auto& actions : staged_actions) {
        if (actions.empty()) ++empty;
        total += static_cast<long long>(actions.size());
        max_len = std::max(max_len, static_cast<long long>(actions.size()));
    }
    double mean_len = staged_actions.empty() ? 0.0 : static_cast<double>(total) / static_cast<double>(staged_actions.size());
    emit(component, event, env, {
        {"input_plan_agents", std::to_string(plan.actions.size())},
        {"processed_staged_agents", std::to_string(staged_actions.size())},
        {"processed_staged_empty_agents", std::to_string(empty)},
        {"processed_staged_total_actions", std::to_string(total)},
        {"processed_staged_mean_length", std::to_string(mean_len)},
        {"processed_staged_max_length", std::to_string(max_len)},
        {"predicted_state_count", std::to_string(predicted_state_count)},
    });
}

void record_commands(const char* component,
                     const char* event,
                     const SharedEnvironment* env,
                     const std::vector<ExecutionCommand>& commands)
{
    if (!enabled()) return;
    long long go = 0;
    long long stop = 0;
    long long delayed_stop = 0;
    long long mid_action_stop = 0;
    for (int i = 0; i < static_cast<int>(commands.size()); ++i) {
        if (commands[i] == ExecutionCommand::GO) {
            ++go;
            continue;
        }
        ++stop;
        if (env && i < static_cast<int>(env->system_states.size())) {
            const State& state = env->system_states[i];
            if (state.delay.inDelay) ++delayed_stop;
            if (state.counter.count > 0 || state.current_action != Action::NA) ++mid_action_stop;
        }
    }
    emit(component, event, env, {
        {"command_count", std::to_string(commands.size())},
        {"go_count", std::to_string(go)},
        {"stop_count", std::to_string(stop)},
        {"stop_rate", commands.empty() ? "0" : std::to_string(static_cast<double>(stop) / static_cast<double>(commands.size()))},
        {"delayed_stop_count", std::to_string(delayed_stop)},
        {"mid_action_stop_count", std::to_string(mid_action_stop)},
    });
}

void record_fallback(const char* component,
                     const char* from,
                     const char* to,
                     const SharedEnvironment* env)
{
    if (!enabled()) return;
    std::string key = std::string(component ? component : "unknown") + ":" + (from ? from : "unknown") + "->" + (to ? to : "unknown");
    long long count = 0;
    {
        std::lock_guard<std::mutex> lock(metrics_mutex());
        count = ++fallback_counters()[key];
    }
    std::map<std::string, std::string> fields;
    fields["fallback_from"] = json_quoted(from ? from : "unknown");
    fields["fallback_to"] = json_quoted(to ? to : "unknown");
    fields["fallback_key"] = json_quoted(key);
    fields["fallback_count"] = std::to_string(count);
    emit(component, "fallback", env, fields);
}

} // namespace lorr_metrics

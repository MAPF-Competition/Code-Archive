#pragma once

// Per-время серия РЕСУРСОВ ПРОЦЕССА: RSS-память (ГБ), CPU-утилизация в
// «эквиваленте занятых ядер» (Δ(utime+stime)/Δwall) и число живых потоков —
// именно ЭТОГО процесса lifelong. Аналог environment_series.hpp, но точка
// съёма — отдельный фоновый поток-сэмплер с периодом LORR_RESOURCE_SERIES_MS
// (default 1000 мс; 0 = выключить): чтение /proc/self/{status,stat} стоит
// микросекунды, за 10k-тиковый iron-прогон набегает ~1-2k точек. Ось X —
// последний sim-тик (resource_series_note_tick, зовётся рядом с
// environment_observe_tick в executor_dispatch).
//
// Собирается под -DLORR_STATS (submission — no-op, ни потока, ни оверхеда).
// Driver-hook (src/motion_metrics.cpp) сериализует массивы в
// out.json["metrics"]["resources"]["series"] (+ агрегаты max/avg → CSV),
// кривые подхватывают scripts/viewer.html и scripts/metrics_viewer.html.
//
// Не-Linux (нет /proc): сэмплер не стартует, серия остаётся пустой — прогоны
// всё равно идут только на Linux-сервере через run_remote.sh.
//
// Header-only: function-local static'и дают единый экземпляр во всех TU.

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <vector>

#ifdef LORR_STATS
#ifdef __linux__
#include <cstdio>
#include <cstring>
#include <unistd.h>
#endif
#include <algorithm>
#endif

namespace straple {

struct resourceSample {
    long tick = 0;                 // последний sim-тик на момент сэмпла (ось X)
    double mem_rss_gb = 0.0;       // VmRSS процесса, ГБ
    double cpu_threads_used = 0.0; // Δ CPU-времени / Δ wall — «занятых ядер»
    long threads_alive = 0;        // Threads: из /proc/self/status
};

inline std::mutex &resource_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<resourceSample> &resource_series_data() {
    static std::vector<resourceSample> v;
    return v;
}

inline std::atomic<long> &resource_series_tick() {
    static std::atomic<long> t{0};
    return t;
}

#ifdef LORR_STATS
namespace resource_series_detail {

struct ProcSnapshot {
    double rss_gb = 0.0;
    long threads = 0;
    double cpu_seconds = 0.0;
    bool ok = false;
};

inline ProcSnapshot read_proc_self() {
    ProcSnapshot snap;
#ifdef __linux__
    if (FILE *status = std::fopen("/proc/self/status", "r")) {
        char line[256];
        while (std::fgets(line, sizeof(line), status) != nullptr) {
            long rss_kb = 0;
            long threads = 0;
            if (std::sscanf(line, "VmRSS: %ld", &rss_kb) == 1) {
                snap.rss_gb = static_cast<double>(rss_kb) / (1024.0 * 1024.0);
            } else if (std::sscanf(line, "Threads: %ld", &threads) == 1) {
                snap.threads = threads;
            }
        }
        std::fclose(status);
    }
    if (FILE *stat_file = std::fopen("/proc/self/stat", "r")) {
        char buffer[1024];
        if (std::fgets(buffer, sizeof(buffer), stat_file) != nullptr) {
            // comm в скобках может содержать пробелы → парсим после ')'.
            // После ') ' идут: state ppid pgrp session tty_nr tpgid flags
            // minflt cminflt majflt cmajflt utime stime (поля 14-15).
            const char *after_comm = std::strrchr(buffer, ')');
            long utime = 0;
            long stime = 0;
            if (after_comm != nullptr
                && std::sscanf(after_comm + 2,
                               "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %ld %ld",
                               &utime, &stime) == 2) {
                const long clock_ticks_per_sec = sysconf(_SC_CLK_TCK);
                if (clock_ticks_per_sec > 0) {
                    snap.cpu_seconds = static_cast<double>(utime + stime)
                                       / static_cast<double>(clock_ticks_per_sec);
                    snap.ok = true;
                }
            }
        }
        std::fclose(stat_file);
    }
#endif
    return snap;
}

} // namespace resource_series_detail
#endif

// Обновить текущий sim-тик (ось X) и лениво стартануть сэмплер-поток при
// первом вызове. Зовётся раз в sim-тик из executor_dispatch. Detached-поток
// живёт до конца процесса; писатель и финальный dump разделены mutex'ом.
inline void resource_series_note_tick(long tick) {
#ifdef LORR_STATS
    resource_series_tick().store(tick, std::memory_order_relaxed);
    static std::once_flag sampler_started;
    std::call_once(sampler_started, []() {
        long period_ms = 1000;
        if (const char *env = std::getenv("LORR_RESOURCE_SERIES_MS");
            env != nullptr && env[0] != '\0') {
            period_ms = std::atol(env);
        }
        if (period_ms <= 0) {
            return;
        }
        std::thread([period_ms]() {
            auto prev = resource_series_detail::read_proc_self();
            auto prev_wall = std::chrono::steady_clock::now();
            while (true) {
                std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
                const auto cur = resource_series_detail::read_proc_self();
                const auto now_wall = std::chrono::steady_clock::now();
                const double wall_seconds =
                        std::chrono::duration<double>(now_wall - prev_wall).count();
                resourceSample sample;
                sample.tick = resource_series_tick().load(std::memory_order_relaxed);
                sample.mem_rss_gb = cur.rss_gb;
                sample.threads_alive = cur.threads;
                if (cur.ok && prev.ok && wall_seconds > 0.0) {
                    sample.cpu_threads_used = std::max(
                            0.0, (cur.cpu_seconds - prev.cpu_seconds) / wall_seconds);
                }
                prev = cur;
                prev_wall = now_wall;
                std::lock_guard<std::mutex> lk(resource_series_mutex());
                resource_series_data().push_back(sample);
            }
        }).detach();
    });
#else
    (void) tick;
#endif
}

} // namespace straple

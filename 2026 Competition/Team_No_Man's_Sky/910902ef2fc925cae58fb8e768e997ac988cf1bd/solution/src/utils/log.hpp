#pragma once

#include <cstdio>
#include <iostream>
#include <unistd.h>
#include <vector>

// Гранулярное компайл-тайм логирование: LOG(CATEGORY, LEVEL, args...).
//
//   LOG(SCHED, DEBUG, "assign r=", r, " -> t=", t);
//   LOG(PLAN, TRACE, "seed row ", agent, ": ", seed_vec);   // std::vector<uint32_t> → [0, 3, 1]
//
// Вывод в stderr, одна строка на вызов:
//   SCHED debug  assign r=7 -> t=42
// где имя категории — цветом (если stderr это терминал), уровень — словом
// (тусклым для info/debug/trace, жёлтым для warn, красным для error). При выводе
// в файл/не-терминал ANSI-коды не печатаются (isatty). Аргументы выводятся подряд
// через operator<< — разделители только из строковых литералов, авто-пробелов нет.
// std::vector печатается как [a, b, c], ЕСЛИ у элемента есть operator<<(ostream,...);
// доменные enum'ы (PlannerType/SchedulerType/...) и ActionType его имеют (печатают имя).
//
// Запись компилируется ТОЛЬКО если её LEVEL <= порога категории; иначе макрос
// разворачивается в ((void)0) — аргументы не парсятся как код и не попадают в
// бинарник (истинный compile-time drop, как ASSERT/FAILED_ASSERT в assert.hpp).
//
// Категории: SCHED PLAN EXEC BRIDGE ENV GENERAL.
// Уровни:    OFF(0) < ERROR(1) < WARN(2) < INFO(3) < DEBUG(4) < TRACE(5).
//
// Пороги задаются на этапе сборки:
//   -DLORR_LOG_LEVEL=<0..5>          — глобальный порог для всех категорий;
//   -DLORR_LOG_SCHED=<0..5> и т.п.   — override отдельной категории.
// Если ничего не задано, порог = INFO (нормальный дефолт: события, не per-tick
// спам). `compile.sh` (submission) передаёт -DLORR_LOG_LEVEL=0 → всё OFF, ноль
// кода. `benchmark.py` может поднять до DEBUG (-DLORR_LOG_LEVEL=4) для подробных
// run-логов планера/scheduler.
//
// DEBUG_LOG(...) (см. debug_log.hpp) — это LOG(GENERAL, DEBUG, ...).

// --- уровни ---
#define LORR_LVL_OFF 0
#define LORR_LVL_ERROR 1
#define LORR_LVL_WARN 2
#define LORR_LVL_INFO 3
#define LORR_LVL_DEBUG 4
#define LORR_LVL_TRACE 5

// --- глобальный порог: дефолт INFO («нормальный» уровень). compile.sh передаёт
// -DLORR_LOG_LEVEL=0 (submission → всё OFF, ноль кода). ---
#ifndef LORR_LOG_LEVEL
# define LORR_LOG_LEVEL LORR_LVL_INFO
#endif

// --- per-category пороги (override -DLORR_LOG_<CAT>; дефолт = глобальный) ---
#ifndef LORR_LOG_SCHED
# define LORR_LOG_SCHED LORR_LOG_LEVEL
#endif
#ifndef LORR_LOG_PLAN
# define LORR_LOG_PLAN LORR_LOG_LEVEL
#endif
#ifndef LORR_LOG_EXEC
# define LORR_LOG_EXEC LORR_LOG_LEVEL
#endif
#ifndef LORR_LOG_BRIDGE
# define LORR_LOG_BRIDGE LORR_LOG_LEVEL
#endif
#ifndef LORR_LOG_ENV
# define LORR_LOG_ENV LORR_LOG_LEVEL
#endif
#ifndef LORR_LOG_GENERAL
# define LORR_LOG_GENERAL LORR_LOG_LEVEL
#endif

// ANSI-коды цвета категорий (применяются только в терминале — см. color_on()).
#define LORR_ANSI_RESET "\033[0m"
#define LORR_ANSI_SCHED "\033[36m"   // cyan
#define LORR_ANSI_PLAN "\033[32m"    // green
#define LORR_ANSI_EXEC "\033[33m"    // amber
#define LORR_ANSI_BRIDGE "\033[35m"  // magenta
#define LORR_ANSI_ENV "\033[34m"     // blue
#define LORR_ANSI_GENERAL "\033[90m" // gray

namespace straple::log {

template <class T>
std::ostream &operator<<(std::ostream &output, const std::vector<T> &items) {
    output << '[';
    for (std::size_t i = 0; i < items.size(); i++) {
        if (i != 0) {
            output << ", ";
        }
        output << items[i];
    }
    output << ']';
    return output;
}

// ANSI печатается только если stderr — терминал (в файле/пайпе коды мешали бы).
inline bool color_on() {
    static const bool is_tty = ::isatty(STDERR_FILENO) != 0;
    return is_tty;
}

// Цвет уровня по первой букве имени (warn → жёлтый, error → красный, иначе тускло).
inline const char *level_color(const char *level) {
    if (level[0] == 'w') {
        return "\033[33m";
    }
    if (level[0] == 'e') {
        return "\033[31m";
    }
    return "\033[2m";
}

// Когда stderr — файл/пайп (бенч-раны), переводим его в полную буферизацию и
// снимаем unitbuf у std::cerr: unbuffered write() на КАЖДУЮ лог-строку под
// диск-штормом (соседние ячейки бенча пишут out.json) блокировал next_command
// в последних тиках → dead-tick цикл Simulator::move → записи за пределы
// чанк-буферов → SIGSEGV-класс (см. predict_quality_sink.cpp — тот же
// механизм). warn/error флашатся сразу (emit ниже); хвост DEBUG/INFO добирает
// fflush(stderr) в saveResults (driver завершается _exit без stdio-cleanup).
// На терминале ничего не меняем (интерактив живой).
inline void buffer_stderr_once() {
    static const bool done = []() {
        if (::isatty(STDERR_FILENO) == 0) {
            std::setvbuf(stderr, nullptr, _IOFBF, 1 << 16);
            std::cerr.unsetf(std::ios::unitbuf);
        }
        return true;
    }();
    (void) done;
}

template <class... Args>
void emit(const char *category, const char *category_color, const char *level, const Args &...args) {
    buffer_stderr_once();
    if (color_on()) {
        std::cerr << category_color << category << LORR_ANSI_RESET << ' '
                  << level_color(level) << level << LORR_ANSI_RESET << "  ";
    } else {
        std::cerr << category << ' ' << level << "  ";
    }
    (std::cerr << ... << args);
    std::cerr << '\n';
    if (level[0] == 'w' || level[0] == 'e') {
        std::cerr.flush();
    }
}

} // namespace straple::log

// LOG(CAT, LVL, ...) → один из gate-макросов ниже через склейку токенов.
#define LOG(category, level, ...) LORR_LOG_GATE_##category##_##level(__VA_ARGS__)

// Ниже — один gate-макрос на пару (категория, уровень). Активен, если порог
// категории дотягивает до уровня; иначе no-op без вычисления аргументов.

// === SCHED ===
#if LORR_LOG_SCHED >= LORR_LVL_ERROR
# define LORR_LOG_GATE_SCHED_ERROR(...) ::straple::log::emit("SCHED", LORR_ANSI_SCHED, "error", __VA_ARGS__)
#else
# define LORR_LOG_GATE_SCHED_ERROR(...) ((void) 0)
#endif
#if LORR_LOG_SCHED >= LORR_LVL_WARN
# define LORR_LOG_GATE_SCHED_WARN(...) ::straple::log::emit("SCHED", LORR_ANSI_SCHED, "warn", __VA_ARGS__)
#else
# define LORR_LOG_GATE_SCHED_WARN(...) ((void) 0)
#endif
#if LORR_LOG_SCHED >= LORR_LVL_INFO
# define LORR_LOG_GATE_SCHED_INFO(...) ::straple::log::emit("SCHED", LORR_ANSI_SCHED, "info", __VA_ARGS__)
#else
# define LORR_LOG_GATE_SCHED_INFO(...) ((void) 0)
#endif
#if LORR_LOG_SCHED >= LORR_LVL_DEBUG
# define LORR_LOG_GATE_SCHED_DEBUG(...) ::straple::log::emit("SCHED", LORR_ANSI_SCHED, "debug", __VA_ARGS__)
#else
# define LORR_LOG_GATE_SCHED_DEBUG(...) ((void) 0)
#endif
#if LORR_LOG_SCHED >= LORR_LVL_TRACE
# define LORR_LOG_GATE_SCHED_TRACE(...) ::straple::log::emit("SCHED", LORR_ANSI_SCHED, "trace", __VA_ARGS__)
#else
# define LORR_LOG_GATE_SCHED_TRACE(...) ((void) 0)
#endif

// === PLAN ===
#if LORR_LOG_PLAN >= LORR_LVL_ERROR
# define LORR_LOG_GATE_PLAN_ERROR(...) ::straple::log::emit("PLAN", LORR_ANSI_PLAN, "error", __VA_ARGS__)
#else
# define LORR_LOG_GATE_PLAN_ERROR(...) ((void) 0)
#endif
#if LORR_LOG_PLAN >= LORR_LVL_WARN
# define LORR_LOG_GATE_PLAN_WARN(...) ::straple::log::emit("PLAN", LORR_ANSI_PLAN, "warn", __VA_ARGS__)
#else
# define LORR_LOG_GATE_PLAN_WARN(...) ((void) 0)
#endif
#if LORR_LOG_PLAN >= LORR_LVL_INFO
# define LORR_LOG_GATE_PLAN_INFO(...) ::straple::log::emit("PLAN", LORR_ANSI_PLAN, "info", __VA_ARGS__)
#else
# define LORR_LOG_GATE_PLAN_INFO(...) ((void) 0)
#endif
#if LORR_LOG_PLAN >= LORR_LVL_DEBUG
# define LORR_LOG_GATE_PLAN_DEBUG(...) ::straple::log::emit("PLAN", LORR_ANSI_PLAN, "debug", __VA_ARGS__)
#else
# define LORR_LOG_GATE_PLAN_DEBUG(...) ((void) 0)
#endif
#if LORR_LOG_PLAN >= LORR_LVL_TRACE
# define LORR_LOG_GATE_PLAN_TRACE(...) ::straple::log::emit("PLAN", LORR_ANSI_PLAN, "trace", __VA_ARGS__)
#else
# define LORR_LOG_GATE_PLAN_TRACE(...) ((void) 0)
#endif

// === EXEC ===
#if LORR_LOG_EXEC >= LORR_LVL_ERROR
# define LORR_LOG_GATE_EXEC_ERROR(...) ::straple::log::emit("EXEC", LORR_ANSI_EXEC, "error", __VA_ARGS__)
#else
# define LORR_LOG_GATE_EXEC_ERROR(...) ((void) 0)
#endif
#if LORR_LOG_EXEC >= LORR_LVL_WARN
# define LORR_LOG_GATE_EXEC_WARN(...) ::straple::log::emit("EXEC", LORR_ANSI_EXEC, "warn", __VA_ARGS__)
#else
# define LORR_LOG_GATE_EXEC_WARN(...) ((void) 0)
#endif
#if LORR_LOG_EXEC >= LORR_LVL_INFO
# define LORR_LOG_GATE_EXEC_INFO(...) ::straple::log::emit("EXEC", LORR_ANSI_EXEC, "info", __VA_ARGS__)
#else
# define LORR_LOG_GATE_EXEC_INFO(...) ((void) 0)
#endif
#if LORR_LOG_EXEC >= LORR_LVL_DEBUG
# define LORR_LOG_GATE_EXEC_DEBUG(...) ::straple::log::emit("EXEC", LORR_ANSI_EXEC, "debug", __VA_ARGS__)
#else
# define LORR_LOG_GATE_EXEC_DEBUG(...) ((void) 0)
#endif
#if LORR_LOG_EXEC >= LORR_LVL_TRACE
# define LORR_LOG_GATE_EXEC_TRACE(...) ::straple::log::emit("EXEC", LORR_ANSI_EXEC, "trace", __VA_ARGS__)
#else
# define LORR_LOG_GATE_EXEC_TRACE(...) ((void) 0)
#endif

// === BRIDGE ===
#if LORR_LOG_BRIDGE >= LORR_LVL_ERROR
# define LORR_LOG_GATE_BRIDGE_ERROR(...) ::straple::log::emit("BRIDGE", LORR_ANSI_BRIDGE, "error", __VA_ARGS__)
#else
# define LORR_LOG_GATE_BRIDGE_ERROR(...) ((void) 0)
#endif
#if LORR_LOG_BRIDGE >= LORR_LVL_WARN
# define LORR_LOG_GATE_BRIDGE_WARN(...) ::straple::log::emit("BRIDGE", LORR_ANSI_BRIDGE, "warn", __VA_ARGS__)
#else
# define LORR_LOG_GATE_BRIDGE_WARN(...) ((void) 0)
#endif
#if LORR_LOG_BRIDGE >= LORR_LVL_INFO
# define LORR_LOG_GATE_BRIDGE_INFO(...) ::straple::log::emit("BRIDGE", LORR_ANSI_BRIDGE, "info", __VA_ARGS__)
#else
# define LORR_LOG_GATE_BRIDGE_INFO(...) ((void) 0)
#endif
#if LORR_LOG_BRIDGE >= LORR_LVL_DEBUG
# define LORR_LOG_GATE_BRIDGE_DEBUG(...) ::straple::log::emit("BRIDGE", LORR_ANSI_BRIDGE, "debug", __VA_ARGS__)
#else
# define LORR_LOG_GATE_BRIDGE_DEBUG(...) ((void) 0)
#endif
#if LORR_LOG_BRIDGE >= LORR_LVL_TRACE
# define LORR_LOG_GATE_BRIDGE_TRACE(...) ::straple::log::emit("BRIDGE", LORR_ANSI_BRIDGE, "trace", __VA_ARGS__)
#else
# define LORR_LOG_GATE_BRIDGE_TRACE(...) ((void) 0)
#endif

// === ENV ===
#if LORR_LOG_ENV >= LORR_LVL_ERROR
# define LORR_LOG_GATE_ENV_ERROR(...) ::straple::log::emit("ENV", LORR_ANSI_ENV, "error", __VA_ARGS__)
#else
# define LORR_LOG_GATE_ENV_ERROR(...) ((void) 0)
#endif
#if LORR_LOG_ENV >= LORR_LVL_WARN
# define LORR_LOG_GATE_ENV_WARN(...) ::straple::log::emit("ENV", LORR_ANSI_ENV, "warn", __VA_ARGS__)
#else
# define LORR_LOG_GATE_ENV_WARN(...) ((void) 0)
#endif
#if LORR_LOG_ENV >= LORR_LVL_INFO
# define LORR_LOG_GATE_ENV_INFO(...) ::straple::log::emit("ENV", LORR_ANSI_ENV, "info", __VA_ARGS__)
#else
# define LORR_LOG_GATE_ENV_INFO(...) ((void) 0)
#endif
#if LORR_LOG_ENV >= LORR_LVL_DEBUG
# define LORR_LOG_GATE_ENV_DEBUG(...) ::straple::log::emit("ENV", LORR_ANSI_ENV, "debug", __VA_ARGS__)
#else
# define LORR_LOG_GATE_ENV_DEBUG(...) ((void) 0)
#endif
#if LORR_LOG_ENV >= LORR_LVL_TRACE
# define LORR_LOG_GATE_ENV_TRACE(...) ::straple::log::emit("ENV", LORR_ANSI_ENV, "trace", __VA_ARGS__)
#else
# define LORR_LOG_GATE_ENV_TRACE(...) ((void) 0)
#endif

// === GENERAL (DEBUG_LOG строится поверх) ===
#if LORR_LOG_GENERAL >= LORR_LVL_ERROR
# define LORR_LOG_GATE_GENERAL_ERROR(...) ::straple::log::emit("GENERAL", LORR_ANSI_GENERAL, "error", __VA_ARGS__)
#else
# define LORR_LOG_GATE_GENERAL_ERROR(...) ((void) 0)
#endif
#if LORR_LOG_GENERAL >= LORR_LVL_WARN
# define LORR_LOG_GATE_GENERAL_WARN(...) ::straple::log::emit("GENERAL", LORR_ANSI_GENERAL, "warn", __VA_ARGS__)
#else
# define LORR_LOG_GATE_GENERAL_WARN(...) ((void) 0)
#endif
#if LORR_LOG_GENERAL >= LORR_LVL_INFO
# define LORR_LOG_GATE_GENERAL_INFO(...) ::straple::log::emit("GENERAL", LORR_ANSI_GENERAL, "info", __VA_ARGS__)
#else
# define LORR_LOG_GATE_GENERAL_INFO(...) ((void) 0)
#endif
#if LORR_LOG_GENERAL >= LORR_LVL_DEBUG
# define LORR_LOG_GATE_GENERAL_DEBUG(...) ::straple::log::emit("GENERAL", LORR_ANSI_GENERAL, "debug", __VA_ARGS__)
#else
# define LORR_LOG_GATE_GENERAL_DEBUG(...) ((void) 0)
#endif
#if LORR_LOG_GENERAL >= LORR_LVL_TRACE
# define LORR_LOG_GATE_GENERAL_TRACE(...) ::straple::log::emit("GENERAL", LORR_ANSI_GENERAL, "trace", __VA_ARGS__)
#else
# define LORR_LOG_GATE_GENERAL_TRACE(...) ((void) 0)
#endif

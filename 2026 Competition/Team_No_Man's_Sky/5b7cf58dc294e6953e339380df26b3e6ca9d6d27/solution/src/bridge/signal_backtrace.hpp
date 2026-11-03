#pragma once

namespace straple {

// Register POSIX fatal-signal handlers and std::terminate hook (stderr + backtrace_symbols_fd).
// Linked only when CMake option LORR_CRASH_STACKTRACE is ON.
void install_signal_backtrace();

// OOM-локализация по файлу: при uncaught std::bad_alloc on_terminate парсит
// стектрейс (backtrace_symbols при -rdynamic) и по имени класса/функции
// первого «нашего» кадра возвращает один из кодов ниже как exit status (вместо
// общего 80) — eval показывает реальный код процесса, так что по числу видно
// файл-источник OOM. Коды — вне ASSERT exit_status (utils/assert.cpp) и
// сигнальных 128+signum.
enum OomSiteCode : int {
    kOomHeuristicMatrix = 76,  // environment/heuristic_matrix.cpp (HM ~69 GiB + build scratch)
    kOomEpibtx          = 77,  // planner/epibtx/epibtx.cpp
    kOomOperationsMap   = 78,  // planner/epibt/operations_map.cpp
    kOomGraphGuidance   = 79,  // environment/graph_guidance.cpp + guidance_map.cpp
};

} // namespace straple

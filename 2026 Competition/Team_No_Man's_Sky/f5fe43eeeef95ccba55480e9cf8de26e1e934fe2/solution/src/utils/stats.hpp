#pragma once

// Единый compile-gate диагностической статистики планнеров (счётчики операций
// и рекурсии, тайминги фаз, гистограммы). Управляется CMake-опцией LORR_STATS:
//   * submission (compile.sh, без -DLORR_STATS) — макрос раскрывается в пустоту,
//     статистика НЕ вычисляется и не стоит ни такта;
//   * benchmark.py — -DLORR_STATS=ON по умолчанию (флаг --no-stats выключает),
//     статистика собирается для анализа.
//
// Использование:
//   LORR_STAT(op_considered_run_++);                 // одиночный statement
//   LORR_STAT(phase_solve_loop_us_ += dt, ++calls_); // несколько через запятую
// Многострочные куски (chrono-замеры, циклы по гистограмме) оборачивай
// обычным `#ifdef LORR_STATS ... #endif`.
//
// Поля-счётчики и getter'ы остаются всегда: память дёшева, а getter при
// выключенной статистике вернёт ноль (поле просто не инкрементируется).

#ifdef LORR_STATS
#define LORR_STAT(...) __VA_ARGS__
#else
#define LORR_STAT(...)
#endif

// StatCounter<T> — скалярный счётчик статистики. Объявляй им ТОЛЬКО чисто-
// диагностические поля (op_*_run_, build_*_run_, phase_*_us_, recursion_total_ и
// т.п.). Функциональные счётчики, от которых зависит ПОВЕДЕНИЕ решения
// (recursion_counter, visited_counter, multi_attempts_build_, cur_push_chain_depth_
// и пр.), оставляй обычным типом — их физически нельзя случайно загейтить.
//
//   * LORR_STATS=ON  — StatCounter<T> это ровно T (alias): семантика без изменений,
//     getter'ы возвращают накопленное значение;
//   * LORR_STATS=OFF — мутации (++/--/+=/-=/=) компилируются в no-op, чтение даёт
//     T{} (0). Поле занимает место, но не вычисляется → submission «не вызывает».
#ifdef LORR_STATS
template <class T>
using StatCounter = T;
#else
template <class T>
struct StatCounter {
    constexpr StatCounter() = default;
    constexpr StatCounter(T) {}
    constexpr StatCounter &operator=(T) { return *this; }
    constexpr StatCounter &operator++() { return *this; }
    constexpr StatCounter operator++(int) { return *this; }
    constexpr StatCounter &operator--() { return *this; }
    constexpr StatCounter operator--(int) { return *this; }
    constexpr StatCounter &operator+=(T) { return *this; }
    constexpr StatCounter &operator-=(T) { return *this; }
    constexpr operator T() const { return T{}; }
};
#endif

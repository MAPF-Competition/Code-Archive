#pragma once

// DEBUG_LOG(...) — частный случай общей системы логирования: LOG(GENERAL, DEBUG, ...).
// Оставлен для совместимости с существующими вызовами. Для нового кода пишите
// LOG(CATEGORY, LEVEL, ...) напрямую — категории SCHED/PLAN/EXEC/BRIDGE/ENV/GENERAL,
// уровни ERROR..TRACE (см. utils/log.hpp). Гейтится compile-time (LORR_LOG_GENERAL
// ← LORR_LOG_LEVEL): в submission (-DLORR_LOG_LEVEL=0) разворачивается в no-op без
// вычисления аргументов — zero overhead, как ASSERT/FAILED_ASSERT в assert.hpp.

#include <utils/log.hpp>

#define DEBUG_LOG(...) LOG(GENERAL, DEBUG, __VA_ARGS__)

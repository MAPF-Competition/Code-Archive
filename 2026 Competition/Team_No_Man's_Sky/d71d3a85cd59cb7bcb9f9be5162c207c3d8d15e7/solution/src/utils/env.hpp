#pragma once

#include <cstdint>
#include <cstdlib>
#include <limits>


namespace straple {

// Единые парсеры LORR_*-env. Незаданная/пустая переменная → fallback; невалидный
// формат (не число / out-of-range) → fallback (не бросают). Ранее эти хелперы
// были размножены copy-paste'ом по graph_guidance / gg_topology_passes /
// priority_field / bridge.

[[nodiscard]] inline uint32_t env_u32(const char *name, uint32_t fallback) {
    const char *raw = std::getenv(name);
    if (raw == nullptr || *raw == '\0') {
        return fallback;
    }
    char *end = nullptr;
    const unsigned long value = std::strtoul(raw, &end, 10);
    if (end == raw || *end != '\0' || value > std::numeric_limits<uint32_t>::max()) {
        return fallback;
    }
    return static_cast<uint32_t>(value);
}

[[nodiscard]] inline int env_int(const char *name, int fallback) {
    const char *raw = std::getenv(name);
    if (raw == nullptr || *raw == '\0') {
        return fallback;
    }
    char *end = nullptr;
    const long value = std::strtol(raw, &end, 10);
    if (end == raw || *end != '\0'
            || value < static_cast<long>(std::numeric_limits<int>::min())
            || value > static_cast<long>(std::numeric_limits<int>::max())) {
        return fallback;
    }
    return static_cast<int>(value);
}

[[nodiscard]] inline double env_double(const char *name, double fallback) {
    const char *raw = std::getenv(name);
    if (raw == nullptr || *raw == '\0') {
        return fallback;
    }
    char *end = nullptr;
    const double value = std::strtod(raw, &end);
    if (end == raw || *end != '\0') {
        return fallback;
    }
    return value;
}

// Флаг: незаданная/пустая → fallback; ровно "0" → false; любое иное → true.
// Это историческая семантика bridge env_flag. Она НЕ трактует "false"/"no" как
// false — расширенную семантику даёт отдельный executor-парсер (env_bool_impl),
// сознательно не унифицирован, чтобы не менять поведение существующих флагов.
[[nodiscard]] inline bool env_bool(const char *name, bool fallback) {
    const char *raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0') {
        return fallback;
    }
    return raw[0] != '0' || raw[1] != '\0';
}

} // namespace straple

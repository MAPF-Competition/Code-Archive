#include <settings.hpp>

#include <algorithm>
#include <cstdlib>
#include <thread>

static uint32_t derive_threads_num() {
    uint32_t hc = std::thread::hardware_concurrency();
    if (hc <= 4) {
        return 1;
    }
    return std::min<uint32_t>(24, hc - 4);
}

const uint32_t THREADS = derive_threads_num();

uint32_t &get_unique_id() {
    static uint32_t unique_id = 0;
    return unique_id;
}

static uint32_t read_env_u32(const char *name, uint32_t fallback) {
    const char *value = std::getenv(name);
    if (value == nullptr || *value == '\0') {
        return fallback;
    }
    return static_cast<uint32_t>(std::strtoul(value, nullptr, 10));
}

uint32_t get_epibt_guide_mode() {
    static const uint32_t mode = read_env_u32("EPIBT_GUIDE", 1);
    return mode;
}

uint32_t get_epibt_max_active() {
    static const uint32_t cap = read_env_u32("EPIBT_MAX_ACTIVE", 0);
    return cap;
}

std::ofstream &Printer::get() const {
    static std::ofstream output;
    return output;
}

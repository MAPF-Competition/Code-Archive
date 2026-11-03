#pragma once

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <ostream>
#include <string>
#include <vector>

#include "planner_cap.h"
#include "SharedEnv.h"
#include "Types.h"

namespace DPFork::StaticGuide {

constexpr char kMagic[8] = {'L', 'O', 'R', 'R', 'W', '0', '0', '1'};
constexpr std::uint32_t kEndianMarker = 0x01020304u;
constexpr std::uint32_t kFlags = 0u;
constexpr std::uint8_t kInt4WidthBytes = 16u;
constexpr std::uint64_t kFnvOffset = 1469598103934665603ull;
constexpr std::uint64_t kFnvPrime = 1099511628211ull;

struct SaveResult {
    bool ok = false;
    std::string error;
};

struct LoadResult {
    bool ok = false;
    bool active = false;
    std::uint32_t active_bucket = 0;
    std::vector<DefaultPlanner::Int4> field;
    std::string error;
};

struct DeadlinePolicy {
    TimePoint guide_astar_end_time;
    TimePoint fw_end_time;
    bool skip_frank_wolfe = false;
    bool minimum_guide_attempt = false;
};

struct GuideBakeStats {
    int tick = 0;
    int active_bucket = 0;
    long long guide_astar_ms = 0;
    long long frank_wolfe_ms = 0;
    long long freed_budget_ms = 0;
    int flow_budget_ms = 0;
    bool static_guide_active = false;
    bool fw_skipped = false;
    bool live_pricing = true;
};

// dp_fork-owned base_flow storage (2026-07-03 hotfix): previously a member
// added to DefaultPlanner::TrajLNS — but the eval server OVERWRITES
// default_planner/* with pristine copies, which broke the submission build
// (6a468802). The baked field lives here instead; astar call sites pass
// &base_flow_store().
inline std::vector<DefaultPlanner::Int4>& base_flow_store() {
    static std::vector<DefaultPlanner::Int4> v;
    return v;
}

// GGO-G1 ship pin (docs/GGO_G1_IMPL.md): a CMA-optimized .w can be engaged as
// a per-map DEFAULT (eval sets no env). Set from MapConfig at planner init.
// path!=nullptr turns arm B ON: load path, lambda, fw_keep all come from here
// unless an env override is present (env always wins).
struct StaticPin {
    const char* path = nullptr;
    int lambda = 100;
    bool fwkeep = false;
};
inline StaticPin& static_pin() { static StaticPin p; return p; }

// GGO-G1 arm B (docs/GGO_G1_IMPL.md §1): LORR_STATIC_GUIDE_LAMBDA in
// HUNDREDTHS. Unset => 100 => read = live + base (HEAD byte-identical). 0 =>
// pure-live = incumbent. The composite read is live + round(lam*base/100).
// function-local static: read once, hot-path safe (C++11 thread-safe init).
inline int lambda_num() {
    static const int env_v = [] {
        const char* p = std::getenv("LORR_STATIC_GUIDE_LAMBDA");
        return p != nullptr && *p != '\0' ? std::atoi(p) : -1;
    }();
    if (env_v >= 0) return env_v;
    if (static_pin().path != nullptr) return static_pin().lambda;
    return 100;
}

// GGO-G1 arm B/P selector. on keeps live-flow pricing while a static base is
// loaded; off keeps the FW repair loop but reads only the static base field.
inline bool fw_keep() {
    static const int env_v = [] {
        const char* p = std::getenv("LORR_STATIC_GUIDE_FWKEEP");
        if (p == nullptr) return -1;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    if (env_v >= 0) return env_v > 0;
    return static_pin().path != nullptr && static_pin().fwkeep;
}

inline bool fw_noprice_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_FW_NOPRICE");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline bool requested() {
    // HOT PATH: live_pricing_enabled() -> active() -> requested() sits under
    // flow_at(), which runs once per guide-A* node expansion (tens of
    // millions of calls per episode on iron-scale maps). A raw per-call
    // getenv here (environ linear scan x 24 guide_par threads) was the
    // fc16e05..e167510 iron -52% eval regression. The env is
    // process-constant, so the tri-state static cache is semantically
    // identical; the map pin stays live-checked.
    static const int env_v = [] {
        const char* p = std::getenv("LORR_STATIC_GUIDE");
        if (p != nullptr &&
            (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0))
            return 1;
        if (p != nullptr &&
            (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0))
            return -1;  // env off is an explicit kill switch over the map pin
        return 0;
    }();
    if (env_v != 0) return env_v > 0;
    return static_pin().path != nullptr;
}

inline bool& runtime_active_ref() {
    static bool active = false;
    return active;
}

inline void set_active(bool active) {
    runtime_active_ref() = active;
}

inline bool active() {
    return requested() && runtime_active_ref();
}

inline bool bake_log_enabled() {
    const char* p = std::getenv("LORR_GUIDE_BAKE_LOG");
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

constexpr int kGuideShareOff = -1;
constexpr int kMaxGuideShare = 100;
constexpr int kMinGuideShare = 0;
constexpr int kMaxFwFloorMs = 50;
constexpr int kFwFloorPercent = 5;

inline int& guide_share_map_default() {
    static int value = kGuideShareOff;
    return value;
}

inline int parse_guide_share(const char* raw, int fallback) {
    if (raw == nullptr || *raw == '\0') return fallback;
    if (std::strcmp(raw, "off") == 0) return kGuideShareOff;
    errno = 0;
    char* end = nullptr;
    const long value = std::strtol(raw, &end, 10);
    if (errno != 0 || end == raw || *end != '\0') return fallback;
    if (value < kMinGuideShare) return fallback;
    if (value > kMaxGuideShare) return kMaxGuideShare;
    return static_cast<int>(value);
}

inline int guide_share() {
    return parse_guide_share(std::getenv("LORR_GUIDE_SHARE"),
                             guide_share_map_default());
}

inline int fw_floor_ms(int budget_ms) {
    if (budget_ms <= 0) return 0;
    const long long floor =
        static_cast<long long>(budget_ms) * kFwFloorPercent / 100;
    return std::min(kMaxFwFloorMs, static_cast<int>(floor));
}

inline int guide_deadline_offset_ms(int budget_ms, int share) {
    if (budget_ms <= 0) return 0;
    if (share < 0) return budget_ms;
    const int clamped_share =
        std::max(kMinGuideShare, std::min(kMaxGuideShare, share));
    const long long raw =
        static_cast<long long>(budget_ms) * clamped_share / 100;
    const int max_guide = std::max(0, budget_ms - fw_floor_ms(budget_ms));
    return std::min(static_cast<int>(raw), max_guide);
}

inline const char* dump_path() {
    const char* p = std::getenv("LORR_STATIC_GUIDE_DUMP_FILE");
    return p != nullptr && *p != '\0' ? p : nullptr;
}

inline int active_bucket(const SharedEnvironment& env) {
    return DPFork::PlannerCap::static_active_limit(&env);
}

inline DeadlinePolicy deadline_policy(TimePoint episode_start,
                                      int flow_budget_ms,
                                      bool static_guide,
                                      bool fw_keep_arm = false) {
    const int budget = std::max(0, flow_budget_ms);
    DeadlinePolicy policy;
    policy.guide_astar_end_time =
        episode_start +
        std::chrono::milliseconds(guide_deadline_offset_ms(
            budget, guide_share()));
    // Static guidance no longer skips the FW loop: the loop is also the fleet
    // guide-path repair mechanism. arm P is modeled by live_pricing_enabled().
    (void)static_guide;
    (void)fw_keep_arm;
    policy.fw_end_time = episode_start + std::chrono::milliseconds(budget);
    policy.skip_frank_wolfe = false;
    policy.minimum_guide_attempt = static_guide && budget == 0;
    return policy;
}

inline bool live_pricing_enabled(bool static_guide,
                                 bool fw_keep_arm,
                                 bool noprice_env) {
    if (noprice_env) return false;
    return !static_guide || fw_keep_arm;
}

inline bool live_pricing_enabled() {
    return live_pricing_enabled(active(), fw_keep(), fw_noprice_enabled());
}

inline int saturating_add_int(int a, int b) {
    const long long v = static_cast<long long>(a) + static_cast<long long>(b);
    if (v > INT_MAX) return INT_MAX;
    if (v < INT_MIN) return INT_MIN;
    return static_cast<int>(v);
}

inline int saturating_mul_int(int a, int b) {
    const long long v = static_cast<long long>(a) * static_cast<long long>(b);
    if (v > INT_MAX) return INT_MAX;
    if (v < INT_MIN) return INT_MIN;
    return static_cast<int>(v);
}

// Pure seam (C2-B2): tests call this with explicit values so all lambda arms
// run in ONE binary (lambda_num() is a function-local static cache).
// read = optional-live + round(lam*base/100). int64 intermediate, clamp ONCE.
inline int flow_at_lambda(const DefaultPlanner::Int4& live,
                          const DefaultPlanner::Int4& base,
                          int dir, int lam,
                          bool include_live = true) {
    const int d = dir & 3;
    const long long add =
        (static_cast<long long>(base.d[d]) * static_cast<long long>(lam)) / 100;
    const long long live_part = include_live ? live.d[d] : 0;
    const long long v = live_part + add;
    return static_cast<int>(std::clamp<long long>(
        v, static_cast<long long>(INT_MIN), static_cast<long long>(INT_MAX)));
}

inline int flow_at(const DefaultPlanner::Int4& live,
                   const DefaultPlanner::Int4& base,
                   int dir) {
    return flow_at_lambda(live, base, dir, lambda_num(),
                          live_pricing_enabled());
}

inline int flow_at(const std::vector<DefaultPlanner::Int4>& live,
                   const std::vector<DefaultPlanner::Int4>* base,
                   int cell,
                   int dir) {
    if (cell < 0 || cell >= static_cast<int>(live.size())) return 0;
    const int d = dir & 3;
    if (base == nullptr ||
        base->size() != live.size() ||
        cell >= static_cast<int>(base->size())) {
        return live_pricing_enabled()
            ? live[static_cast<std::size_t>(cell)].d[d]
            : 0;
    }
    return flow_at_lambda(live[static_cast<std::size_t>(cell)],
                          (*base)[static_cast<std::size_t>(cell)], d,
                          lambda_num(), live_pricing_enabled());
}

inline std::uint64_t fnv1a64(const std::vector<unsigned char>& bytes) {
    std::uint64_t h = kFnvOffset;
    for (unsigned char b : bytes) {
        h ^= static_cast<std::uint64_t>(b);
        h *= kFnvPrime;
    }
    return h;
}

inline void append_u8(std::vector<unsigned char>& out, std::uint8_t v) {
    out.push_back(v);
}

inline void append_u32(std::vector<unsigned char>& out, std::uint32_t v) {
    for (int i = 0; i < 4; ++i)
        out.push_back(static_cast<unsigned char>((v >> (i * 8)) & 0xffu));
}

inline void append_u64(std::vector<unsigned char>& out, std::uint64_t v) {
    for (int i = 0; i < 8; ++i)
        out.push_back(static_cast<unsigned char>((v >> (i * 8)) & 0xffu));
}

inline void append_i32(std::vector<unsigned char>& out, int v) {
    append_u32(out, static_cast<std::uint32_t>(v));
}

inline bool read_u8(const std::vector<unsigned char>& bytes,
                    std::size_t& off,
                    std::uint8_t& v) {
    if (off + 1 > bytes.size()) return false;
    v = bytes[off++];
    return true;
}

inline bool read_u32(const std::vector<unsigned char>& bytes,
                     std::size_t& off,
                     std::uint32_t& v) {
    if (off + 4 > bytes.size()) return false;
    v = 0;
    for (int i = 0; i < 4; ++i)
        v |= static_cast<std::uint32_t>(bytes[off++]) << (i * 8);
    return true;
}

inline bool read_u64(const std::vector<unsigned char>& bytes,
                     std::size_t& off,
                     std::uint64_t& v) {
    if (off + 8 > bytes.size()) return false;
    v = 0;
    for (int i = 0; i < 8; ++i)
        v |= static_cast<std::uint64_t>(bytes[off++]) << (i * 8);
    return true;
}

inline int decode_i32(const std::vector<unsigned char>& bytes,
                      std::size_t& off) {
    std::uint32_t v = 0;
    (void)read_u32(bytes, off, v);
    return static_cast<int>(v);
}

inline std::vector<unsigned char> encode_body(
        const std::vector<DefaultPlanner::Int4>& field) {
    std::vector<unsigned char> body;
    body.reserve(field.size() * 4 * sizeof(std::int32_t));
    for (const DefaultPlanner::Int4& f : field)
        for (int d = 0; d < 4; ++d) append_i32(body, f.d[d]);
    return body;
}

inline SaveResult save_artifact(const std::string& path,
                                const SharedEnvironment& env,
                                const std::vector<DefaultPlanner::Int4>& field,
                                std::uint32_t active_bucket) {
    if (field.size() != env.map.size()) {
        return {false, "field size mismatch"};
    }
    std::vector<unsigned char> body = encode_body(field);
    std::vector<unsigned char> bytes;
    bytes.reserve(8 + 4 * 6 + 1 + body.size() + 8);
    for (char c : kMagic) bytes.push_back(static_cast<unsigned char>(c));
    append_u32(bytes, static_cast<std::uint32_t>(env.rows));
    append_u32(bytes, static_cast<std::uint32_t>(env.cols));
    append_u32(bytes, static_cast<std::uint32_t>(env.map.size()));
    append_u32(bytes, active_bucket);
    append_u32(bytes, kEndianMarker);
    append_u32(bytes, kFlags);
    append_u8(bytes, kInt4WidthBytes);
    bytes.insert(bytes.end(), body.begin(), body.end());
    append_u64(bytes, fnv1a64(body));

    std::ofstream out(path, std::ios::binary);
    if (!out) return {false, "cannot open output"};
    out.write(reinterpret_cast<const char*>(bytes.data()),
              static_cast<std::streamsize>(bytes.size()));
    if (!out) return {false, "write failed"};
    return {true, ""};
}

inline SaveResult dump_field(const std::string& path,
                             const SharedEnvironment& env,
                             const std::vector<DefaultPlanner::Int4>& field) {
    return save_artifact(path, env, field,
                         static_cast<std::uint32_t>(active_bucket(env)));
}

inline LoadResult fail(std::string error) {
    LoadResult r;
    r.error = std::move(error);
    return r;
}

inline LoadResult load_artifact(const std::string& path,
                                const SharedEnvironment& env) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return fail("cannot open input");
    std::vector<unsigned char> bytes(
        (std::istreambuf_iterator<char>(in)),
        std::istreambuf_iterator<char>());

    constexpr std::size_t kHeaderBytes = 8 + 4 * 6 + 1;
    if (bytes.size() < kHeaderBytes + 8) return fail("truncated header");
    for (int i = 0; i < 8; ++i) {
        if (bytes[static_cast<std::size_t>(i)] !=
            static_cast<unsigned char>(kMagic[i])) {
            return fail("bad magic");
        }
    }
    std::size_t off = 8;
    std::uint32_t rows = 0, cols = 0, cells = 0, bucket = 0;
    std::uint32_t endian = 0, flags = 0;
    std::uint8_t width = 0;
    if (!read_u32(bytes, off, rows) ||
        !read_u32(bytes, off, cols) ||
        !read_u32(bytes, off, cells) ||
        !read_u32(bytes, off, bucket) ||
        !read_u32(bytes, off, endian) ||
        !read_u32(bytes, off, flags) ||
        !read_u8(bytes, off, width)) {
        return fail("truncated header");
    }
    if (rows != static_cast<std::uint32_t>(env.rows) ||
        cols != static_cast<std::uint32_t>(env.cols) ||
        cells != static_cast<std::uint32_t>(env.map.size())) {
        return fail("shape mismatch");
    }
    if (endian != kEndianMarker) return fail("unsupported endian");
    if (flags != kFlags) return fail("unsupported flags");
    if (width != kInt4WidthBytes) return fail("int4 width mismatch");

    const std::size_t body_bytes = static_cast<std::size_t>(cells) * 4u * 4u;
    if (bytes.size() != off + body_bytes + 8u) return fail("size mismatch");
    std::vector<unsigned char> body(bytes.begin() + static_cast<long>(off),
                                    bytes.begin() + static_cast<long>(off + body_bytes));
    std::size_t checksum_off = off + body_bytes;
    std::uint64_t checksum = 0;
    if (!read_u64(bytes, checksum_off, checksum)) return fail("truncated checksum");
    if (checksum != fnv1a64(body)) return fail("checksum mismatch");

    LoadResult result;
    result.ok = true;
    result.active = true;
    result.active_bucket = bucket;
    result.field.assign(cells, DefaultPlanner::Int4{{0, 0, 0, 0}});
    std::size_t body_off = 0;
    for (std::uint32_t c = 0; c < cells; ++c)
        for (int d = 0; d < 4; ++d)
            result.field[c].d[d] = decode_i32(body, body_off);
    return result;
}

inline void emit_guide_bake_stats(std::ostream& out,
                                  const GuideBakeStats& stats) {
    out << "[GUIDE_BAKE] tick=" << stats.tick
        << " active_bucket=" << stats.active_bucket
        << " guide_astar_ms=" << stats.guide_astar_ms
        << " fw_ms=" << stats.frank_wolfe_ms
        << " flow_budget_ms=" << stats.flow_budget_ms
        << " freed_budget_ms=" << stats.freed_budget_ms
        << " static=" << (stats.static_guide_active ? 1 : 0)
        << " fw_skipped=" << (stats.fw_skipped ? 1 : 0)
        << " live_pricing=" << (stats.live_pricing ? 1 : 0)
        << '\n';
}

}  // namespace DPFork::StaticGuide

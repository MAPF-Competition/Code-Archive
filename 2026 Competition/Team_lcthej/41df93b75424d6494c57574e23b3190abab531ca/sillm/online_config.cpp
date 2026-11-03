#include "online_config.h"

#include <array>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "SharedEnv.h"
#include "nlohmann/json.hpp"

namespace sillm {
namespace {

std::string lower(std::string value)
{
    for (char& ch : value) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return value;
}

bool parseBoolString(const std::string& value, bool default_value)
{
    const std::string v = lower(value);
    if (v == "1" || v == "true" || v == "yes" || v == "on") return true;
    if (v == "0" || v == "false" || v == "no" || v == "off") return false;
    return default_value;
}

int envInt(const char* name, int default_value)
{
    const char* raw = std::getenv(name);
    if (!raw || std::string(raw).empty()) return default_value;
    try { return std::stoi(raw); }
    catch (...) { return default_value; }
}

std::size_t envSize(const char* name, std::size_t default_value)
{
    const char* raw = std::getenv(name);
    if (!raw || std::string(raw).empty()) return default_value;
    try { return static_cast<std::size_t>(std::stoull(raw)); }
    catch (...) { return default_value; }
}

std::string jsonString(const nlohmann::json& j, const char* key, const std::string& current)
{
    if (!j.contains(key) || j.at(key).is_null()) return current;
    if (!j.at(key).is_string()) throw std::runtime_error(std::string("manifest key is not a string: ") + key);
    return j.at(key).get<std::string>();
}

bool jsonBool(const nlohmann::json& j, const char* key, bool current)
{
    if (!j.contains(key) || j.at(key).is_null()) return current;
    if (j.at(key).is_boolean()) return j.at(key).get<bool>();
    if (j.at(key).is_string()) return parseBoolString(j.at(key).get<std::string>(), current);
    throw std::runtime_error(std::string("manifest key is not a boolean: ") + key);
}

int jsonInt(const nlohmann::json& j, const char* key, int current)
{
    if (!j.contains(key) || j.at(key).is_null()) return current;
    if (!j.at(key).is_number_integer()) throw std::runtime_error(std::string("manifest key is not an integer: ") + key);
    return j.at(key).get<int>();
}

std::size_t jsonSize(const nlohmann::json& j, const char* key, std::size_t current)
{
    if (!j.contains(key) || j.at(key).is_null()) return current;
    if (!j.at(key).is_number_unsigned() && !j.at(key).is_number_integer()) throw std::runtime_error(std::string("manifest key is not an integer: ") + key);
    return static_cast<std::size_t>(j.at(key).get<unsigned long long>());
}

uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

std::string sha256BytesHex(const std::vector<unsigned char>& data)
{
    static constexpr std::array<uint32_t, 64> k = {
        0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
        0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
        0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
        0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
        0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
        0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
        0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
        0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u};

    std::vector<unsigned char> msg = data;
    const uint64_t bit_len = static_cast<uint64_t>(msg.size()) * 8ULL;
    msg.push_back(0x80u);
    while ((msg.size() % 64u) != 56u) msg.push_back(0u);
    for (int i = 7; i >= 0; --i) msg.push_back(static_cast<unsigned char>((bit_len >> (i * 8)) & 0xffu));

    uint32_t h0 = 0x6a09e667u, h1 = 0xbb67ae85u, h2 = 0x3c6ef372u, h3 = 0xa54ff53au;
    uint32_t h4 = 0x510e527fu, h5 = 0x9b05688cu, h6 = 0x1f83d9abu, h7 = 0x5be0cd19u;

    for (std::size_t chunk = 0; chunk < msg.size(); chunk += 64)
    {
        uint32_t w[64];
        for (int i = 0; i < 16; ++i)
        {
            const std::size_t off = chunk + static_cast<std::size_t>(i) * 4u;
            w[i] = (static_cast<uint32_t>(msg[off]) << 24) |
                   (static_cast<uint32_t>(msg[off + 1]) << 16) |
                   (static_cast<uint32_t>(msg[off + 2]) << 8) |
                   (static_cast<uint32_t>(msg[off + 3]));
        }
        for (int i = 16; i < 64; ++i)
        {
            const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h0, b = h1, c = h2, d = h3, e = h4, f = h5, g = h6, h = h7;
        for (int i = 0; i < 64; ++i)
        {
            const uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t temp1 = h + S1 + ch + k[i] + w[i];
            const uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = S0 + maj;
            h = g; g = f; f = e; e = d + temp1; d = c; c = b; b = a; a = temp1 + temp2;
        }
        h0 += a; h1 += b; h2 += c; h3 += d; h4 += e; h5 += f; h6 += g; h7 += h;
    }

    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (uint32_t h : {h0, h1, h2, h3, h4, h5, h6, h7}) oss << std::setw(8) << h;
    return oss.str();
}

} // namespace

bool envFlagEnabled(const char* name, bool default_value)
{
    const char* raw = std::getenv(name);
    if (!raw) return default_value;
    return parseBoolString(raw, default_value);
}

std::optional<std::string> envString(const char* name)
{
    const char* raw = std::getenv(name);
    if (!raw || std::string(raw).empty()) return std::nullopt;
    return std::string(raw);
}

GuidanceMode parseGuidanceMode(const std::string& value, GuidanceMode fallback)
{
    const std::string v = lower(value);
    if (v == "bd" || v == "backward_dijkstra" || v == "backward-dijkstra") return GuidanceMode::BackwardDijkstra;
    if (v == "sg" || v == "static" || v == "static_guidance") return GuidanceMode::Static;
    if (v == "dg" || v == "dynamic" || v == "dynamic_guidance") return GuidanceMode::Dynamic;
    if (v == "fallback") return GuidanceMode::Fallback;
    return fallback;
}

ObservationMode parseObservationMode(const std::string& value, ObservationMode fallback)
{
    const std::string v = lower(value);
    if (v == "paper" || v == "paper_v1" || v == "v1") return ObservationMode::PaperV1;
    if (v == "lorr" || v == "lorr_v2" || v == "v2") return ObservationMode::LorrV2;
    return fallback;
}

std::string resolveAuxPath(const SharedEnvironment& env, const std::string& path)
{
    if (path.empty()) return "";
    std::filesystem::path p(path);
    if (p.is_absolute()) return p.string();
    if (!env.file_storage_path.empty()) return (std::filesystem::path(env.file_storage_path) / p).string();
    return p.string();
}

std::string sha256FileHex(const std::string& path, std::string* error)
{
    std::ifstream in(path, std::ios::binary);
    if (!in.is_open())
    {
        if (error) *error = "failed to open file for sha256: " + path;
        return "";
    }
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return sha256BytesHex(bytes);
}

bool verifyFileSha256(const std::string& path, const std::string& expected_hex, std::string* error)
{
    if (expected_hex.empty()) return true;
    std::string err;
    const std::string actual = sha256FileHex(path, &err);
    if (actual.empty())
    {
        if (error) *error = err;
        return false;
    }
    if (lower(actual) != lower(expected_hex))
    {
        if (error) *error = "sha256 mismatch for " + path + ": expected " + expected_hex + ", got " + actual;
        return false;
    }
    return true;
}

OnlineConfig loadOnlineConfig(const SharedEnvironment& env)
{
    OnlineConfig cfg;
    cfg.enabled = envFlagEnabled("LORR_SILLM_ENABLE", false) &&
                  !envFlagEnabled("LORR_SILLM_DISABLE", false);
    cfg.require_model = envFlagEnabled("LORR_SILLM_REQUIRE_MODEL", false);
    cfg.model_path = envString("LORR_SILLM_MODEL_PATH").value_or("");
    cfg.model_sha256 = envString("LORR_SILLM_MODEL_SHA256").value_or("");
    cfg.model_manifest_path = envString("LORR_SILLM_MODEL_MANIFEST").value_or("");
    cfg.device = envString("LORR_SILLM_DEVICE").value_or(cfg.device);
    cfg.static_weights_path = envString("LORR_SILLM_STATIC_WEIGHTS").value_or("");
    cfg.guidance_mode = parseGuidanceMode(envString("LORR_SILLM_GUIDANCE_MODE").value_or("BD"));
    cfg.observation_mode = parseObservationMode(envString("LORR_SILLM_OBS_MODE").value_or("lorr_v2"));
    cfg.observation_radius = envInt("LORR_SILLM_OBS_RADIUS", cfg.observation_radius);
    cfg.horizon = envInt("LORR_SILLM_HORIZON", cfg.horizon);
    cfg.timeout_guard_ms = envInt("LORR_SILLM_TIMEOUT_GUARD_MS", cfg.timeout_guard_ms);
    cfg.guidance_cache_capacity = envSize("LORR_SILLM_GUIDANCE_CACHE", cfg.guidance_cache_capacity);
    cfg.dynamic_expansion_budget = envSize("LORR_SILLM_DYNAMIC_BUDGET", cfg.dynamic_expansion_budget);

    try
    {
        if (!cfg.model_manifest_path.empty())
        {
            const std::string manifest = resolveAuxPath(env, cfg.model_manifest_path);
            std::ifstream in(manifest);
            if (!in.is_open()) throw std::runtime_error("failed to open model manifest: " + manifest);
            nlohmann::json j = nlohmann::json::parse(in);
            cfg.model_path = jsonString(j, "model_path", cfg.model_path);
            cfg.model_sha256 = jsonString(j, "sha256", cfg.model_sha256);
            cfg.device = jsonString(j, "device", cfg.device);
            cfg.static_weights_path = jsonString(j, "static_weights_path", cfg.static_weights_path);
            cfg.require_model = jsonBool(j, "require_model", cfg.require_model);
            cfg.observation_radius = jsonInt(j, "observation_radius", cfg.observation_radius);
            cfg.horizon = jsonInt(j, "horizon", cfg.horizon);
            cfg.timeout_guard_ms = jsonInt(j, "timeout_guard_ms", cfg.timeout_guard_ms);
            cfg.guidance_cache_capacity = jsonSize(j, "guidance_cache_capacity", cfg.guidance_cache_capacity);
            cfg.dynamic_expansion_budget = jsonSize(j, "dynamic_expansion_budget", cfg.dynamic_expansion_budget);
            if (j.contains("guidance_mode") && j.at("guidance_mode").is_string())
                cfg.guidance_mode = parseGuidanceMode(j.at("guidance_mode").get<std::string>(), cfg.guidance_mode);
            if (j.contains("observation_mode") && j.at("observation_mode").is_string())
                cfg.observation_mode = parseObservationMode(j.at("observation_mode").get<std::string>(), cfg.observation_mode);
        }
    }
    catch (const std::exception& e)
    {
        cfg.config_error = e.what();
        if (cfg.require_model) throw;
    }

    if (cfg.observation_radius < 0) cfg.observation_radius = 0;
    if (cfg.horizon < 1) cfg.horizon = 1;
    if (cfg.timeout_guard_ms < 0) cfg.timeout_guard_ms = 0;
    if (cfg.guidance_cache_capacity == 0) cfg.guidance_cache_capacity = 1;
    return cfg;
}

} // namespace sillm

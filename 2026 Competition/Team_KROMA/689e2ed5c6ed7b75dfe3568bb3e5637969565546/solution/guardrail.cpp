#include "guardrail.h"

#include "nlohmann/json.hpp"

#include <cctype>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace DefaultPlanner {
namespace {

uint8_t bit_for_direction(int direction)
{
    static const uint8_t bits[4] = {1, 2, 4, 8};
    return (direction >= 0 && direction < 4) ? bits[direction] : 0;
}

fs::path executable_dir()
{
    std::error_code ec;
    fs::path exe = fs::read_symlink("/proc/self/exe", ec);
    if (ec || exe.empty()) return {};
    return exe.parent_path();
}

std::string sha256_hex(const std::string& payload);

std::vector<fs::path> candidate_files(const SharedEnvironment* env)
{
    const std::string key = Guardrail::map_key(env->map_name);
    const std::string file = key + ".guardrail.json";
    std::vector<fs::path> candidates;
    candidates.push_back(fs::path("precompute") / "guardrails" / file);
    candidates.push_back(fs::path(".") / "precompute" / "guardrails" / file);
    candidates.push_back(fs::path("..") / "precompute" / "guardrails" / file);

    const fs::path exe_dir = executable_dir();
    if (!exe_dir.empty())
    {
        candidates.push_back(exe_dir / "precompute" / "guardrails" / file);
        candidates.push_back(exe_dir.parent_path() / "precompute" / "guardrails" / file);
    }
    return candidates;
}

uint32_t rotr32(uint32_t x, uint32_t n)
{
    return (x >> n) | (x << (32 - n));
}

std::string sha256_hex(const std::string& payload)
{
    static const uint32_t k[64] = {
        0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U,
        0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
        0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
        0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
        0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
        0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
        0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
        0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
        0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
        0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
        0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U,
        0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
        0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U,
        0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
        0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
        0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
    };

    std::vector<uint8_t> data(payload.begin(), payload.end());
    const uint64_t bit_len = static_cast<uint64_t>(data.size()) * 8ULL;
    data.push_back(0x80U);
    while ((data.size() % 64) != 56)
    {
        data.push_back(0);
    }
    for (int shift = 56; shift >= 0; shift -= 8)
    {
        data.push_back(static_cast<uint8_t>((bit_len >> shift) & 0xFFU));
    }

    uint32_t h[8] = {
        0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
        0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U,
    };

    for (std::size_t offset = 0; offset < data.size(); offset += 64)
    {
        uint32_t w[64] = {};
        for (int i = 0; i < 16; ++i)
        {
            const std::size_t j = offset + static_cast<std::size_t>(i) * 4;
            w[i] = (static_cast<uint32_t>(data[j]) << 24) |
                   (static_cast<uint32_t>(data[j + 1]) << 16) |
                   (static_cast<uint32_t>(data[j + 2]) << 8) |
                   static_cast<uint32_t>(data[j + 3]);
        }
        for (int i = 16; i < 64; ++i)
        {
            const uint32_t s0 = rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }

        uint32_t a = h[0];
        uint32_t b = h[1];
        uint32_t c = h[2];
        uint32_t d = h[3];
        uint32_t e = h[4];
        uint32_t f = h[5];
        uint32_t g = h[6];
        uint32_t hh = h[7];

        for (int i = 0; i < 64; ++i)
        {
            const uint32_t s1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t temp1 = hh + s1 + ch + k[i] + w[i];
            const uint32_t s0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = s0 + maj;

            hh = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }

        h[0] += a;
        h[1] += b;
        h[2] += c;
        h[3] += d;
        h[4] += e;
        h[5] += f;
        h[6] += g;
        h[7] += hh;
    }

    std::ostringstream out;
    out << std::hex << std::setfill('0');
    for (uint32_t value : h)
    {
        out << std::setw(8) << value;
    }
    return out.str();
}

} // namespace

Guardrail& Guardrail::instance()
{
    static Guardrail g;
    return g;
}

std::string Guardrail::map_key(const std::string& map_name)
{
    fs::path p(map_name);
    std::string key = p.filename().string();
    const std::string suffix = ".map";
    if (key.size() >= suffix.size() &&
        key.compare(key.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
        key.erase(key.size() - suffix.size());
    }
    for (char& ch : key)
    {
        if (!(std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-' || ch == '.'))
        {
            ch = '_';
        }
    }
    return key;
}

std::string Guardrail::grid_sha256(const SharedEnvironment& env)
{
    std::string binary;
    binary.reserve(env.map.size());
    for (int cell : env.map)
    {
        binary.push_back(cell == 1 ? '1' : '0');
    }

    std::ostringstream payload;
    payload << "rows=" << env.rows << "\n"
            << "cols=" << env.cols << "\n"
            << "grid=" << binary << "\n";
    return sha256_hex(payload.str());
}

void Guardrail::try_load(const SharedEnvironment* env)
{
    reset_for_tests();
    if (env == nullptr) return;
    const char* disabled = std::getenv("LORR_DISABLE_GUARDRAIL");
    if (disabled != nullptr && *disabled != '\0' && std::string(disabled) != "0")
    {
        std::cerr << "[GUARDRAIL] disabled by LORR_DISABLE_GUARDRAIL\n";
        return;
    }
    for (const auto& candidate : candidate_files(env))
    {
        std::error_code ec;
        if (fs::is_regular_file(candidate, ec) && !ec)
        {
            load_from_file(candidate, *env);
            return;
        }
    }
    std::cerr << "[GUARDRAIL] no file for map=" << env->map_name << "\n";
}

void Guardrail::load_from_file_for_tests(const fs::path& path, const SharedEnvironment& env)
{
    reset_for_tests();
    load_from_file(path, env);
}

void Guardrail::set_masks_for_tests(const SharedEnvironment& env, const std::vector<uint8_t>& masks)
{
    reset_for_tests();
    commit_masks(env, masks, "<test>");
}

void Guardrail::reset_for_tests()
{
    ready_ = false;
    rows_ = 0;
    cols_ = 0;
    blocked_edges_ = 0;
    map_key_.clear();
    source_.clear();
    masks_.clear();
}

uint8_t Guardrail::mask_at(int loc) const
{
    if (!ready_ || loc < 0 || loc >= static_cast<int>(masks_.size())) return 0;
    return masks_[loc];
}

bool Guardrail::blocks_direction(int loc, int direction) const
{
    return (mask_at(loc) & bit_for_direction(direction)) != 0;
}

bool Guardrail::blocks_move(int loc, int loc2, const SharedEnvironment* env) const
{
    if (!ready_ || env == nullptr) return false;
    const int diff = loc2 - loc;
    int direction = -1;
    if (diff == 1) direction = 0;
    else if (diff == env->cols) direction = 1;
    else if (diff == -1) direction = 2;
    else if (diff == -env->cols) direction = 3;
    if (direction < 0) return false;
    return blocks_direction(loc, direction);
}

void Guardrail::load_from_file(const fs::path& path, const SharedEnvironment& env)
{
    try
    {
        std::ifstream in(path);
        nlohmann::json doc;
        in >> doc;

        if (doc.value("version", 0) != 1 ||
            doc.value("rows", -1) != env.rows ||
            doc.value("cols", -1) != env.cols ||
            doc.value("grid_sha256", std::string()) != grid_sha256(env) ||
            doc.value("encoding", std::string()) != "row_hex_masks")
        {
            std::cerr << "[GUARDRAIL] invalid file for map=" << env.map_name
                      << " path=" << path << " -- ignored\n";
            return;
        }

        const auto rows = doc.at("masks").get<std::vector<std::string>>();
        if (static_cast<int>(rows.size()) != env.rows)
        {
            std::cerr << "[GUARDRAIL] invalid row count path=" << path << " -- ignored\n";
            return;
        }

        std::vector<uint8_t> masks;
        masks.reserve(static_cast<std::size_t>(env.rows) * static_cast<std::size_t>(env.cols));
        for (const auto& row : rows)
        {
            if (static_cast<int>(row.size()) != env.cols)
            {
                std::cerr << "[GUARDRAIL] invalid col count path=" << path << " -- ignored\n";
                return;
            }
            for (char ch : row)
            {
                if (!std::isxdigit(static_cast<unsigned char>(ch)))
                {
                    std::cerr << "[GUARDRAIL] invalid mask value path=" << path << " -- ignored\n";
                    return;
                }
                masks.push_back(static_cast<uint8_t>(std::stoi(std::string(1, ch), nullptr, 16) & 0xF));
            }
        }

        commit_masks(env, std::move(masks), path.string());
        std::cerr << "[GUARDRAIL] loaded map=" << env.map_name
                  << " blocked_edges=" << blocked_edges_ << "\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << "[GUARDRAIL] invalid file for map=" << env.map_name
                  << " path=" << path << " error=" << e.what() << " -- ignored\n";
    }
}

void Guardrail::commit_masks(const SharedEnvironment& env,
                             std::vector<uint8_t> masks,
                             const std::string& source)
{
    if (static_cast<int>(masks.size()) != env.rows * env.cols) return;

    int count = 0;
    for (int loc = 0; loc < static_cast<int>(masks.size()); ++loc)
    {
        masks[loc] &= 0xF;
        if (env.map[loc] == 1) masks[loc] = 0;
        for (int bit = 0; bit < 4; ++bit)
        {
            if ((masks[loc] & (1 << bit)) != 0) count++;
        }
    }

    rows_ = env.rows;
    cols_ = env.cols;
    map_key_ = map_key(env.map_name);
    source_ = source;
    masks_ = std::move(masks);
    blocked_edges_ = count;
    ready_ = true;
}

} // namespace DefaultPlanner

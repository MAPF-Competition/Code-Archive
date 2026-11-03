#include "RLPolicy.h"
#include <cstdio>
#include <cstring>
#include <iostream>

bool RLPolicy::load(const std::vector<std::string>& candidate_paths)
{
    for (const auto& path : candidate_paths) {
        FILE* f = std::fopen(path.c_str(), "rb");
        if (!f) continue;

        // Header: "MLP1" + 4 int32 dims
        char magic[4];
        if (std::fread(magic, 1, 4, f) != 4 || std::memcmp(magic, "MLP1", 4) != 0) {
            std::fclose(f);
            continue;
        }
        int dims[4];
        if (std::fread(dims, sizeof(int), 4, f) != 4) {
            std::fclose(f);
            continue;
        }
        in_ = dims[0]; h1_ = dims[1]; h2_ = dims[2]; out_ = dims[3];

        auto read_arr = [&](std::vector<float>& v, size_t n) {
            v.resize(n);
            return std::fread(v.data(), sizeof(float), n, f) == n;
        };
        bool ok =
            read_arr(W0_, (size_t)h1_ * in_) &&
            read_arr(b0_, (size_t)h1_) &&
            read_arr(W1_, (size_t)h2_ * h1_) &&
            read_arr(b1_, (size_t)h2_) &&
            read_arr(W2_, (size_t)out_ * h2_) &&
            read_arr(b2_, (size_t)out_);
        std::fclose(f);

        if (!ok) continue;
        loaded_ = true;
        std::cerr << "[RLPolicy] Loaded " << path
                  << " (" << in_ << "->" << h1_ << "->" << h2_ << "->" << out_ << ")\n";
        return true;
    }
    return false;
}

void RLPolicy::forward(const float* x, float* logits) const
{
    // h1 = ReLU(W0 x + b0)
    float h1[256];  // we know h1_ ≤ 128
    for (int i = 0; i < h1_; i++) {
        float s = b0_[i];
        const float* w = W0_.data() + (size_t)i * in_;
        for (int j = 0; j < in_; j++) s += w[j] * x[j];
        h1[i] = s > 0.0f ? s : 0.0f;
    }
    // h2 = ReLU(W1 h1 + b1)
    float h2[128];
    for (int i = 0; i < h2_; i++) {
        float s = b1_[i];
        const float* w = W1_.data() + (size_t)i * h1_;
        for (int j = 0; j < h1_; j++) s += w[j] * h1[j];
        h2[i] = s > 0.0f ? s : 0.0f;
    }
    // out = W2 h2 + b2
    for (int i = 0; i < out_; i++) {
        float s = b2_[i];
        const float* w = W2_.data() + (size_t)i * h2_;
        for (int j = 0; j < h2_; j++) s += w[j] * h2[j];
        logits[i] = s;
    }
}

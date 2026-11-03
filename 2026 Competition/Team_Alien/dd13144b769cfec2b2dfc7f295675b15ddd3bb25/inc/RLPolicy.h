#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// Lightweight MLP policy for executor GO/STOP decisions.
// Replaces a TorchScript model (29 -> 128 -> 64 -> 2) with hand-coded
// matrix multiplies — no LibTorch dependency, no ABI conflicts, no shared lib.
//
// Binary format (models/bc_policy.bin):
//   "MLP1" magic (4 bytes)
//   in_dim, h1_dim, h2_dim, out_dim (4 × int32 little-endian)
//   W0 [h1 × in], b0 [h1], W1 [h2 × h1], b1 [h2], W2 [out × h2], b2 [out]
//   All float32, row-major.
//
// Behavior:
//   - load() returns true on success. Caller can check loaded() and skip the
//     gate if the file isn't there (graceful fallback to default MCP).
class RLPolicy {
public:
    RLPolicy() = default;
    ~RLPolicy() = default;

    // Try to load weights from a list of candidate paths. First match wins.
    // Returns true if a valid model was loaded, false if all paths failed.
    bool load(const std::vector<std::string>& candidate_paths);

    bool loaded() const { return loaded_; }
    int input_dim() const { return in_; }

    // Forward pass for a single feature vector. logits[0] = STOP, logits[1] = GO.
    // Caller is responsible for ensuring x.size() == input_dim().
    void forward(const float* x, float* logits) const;

    // Convenience: returns true if GO is preferred (logit[1] > logit[0]).
    bool predict_go(const float* x) const {
        float logits[2];
        forward(x, logits);
        return logits[1] > logits[0];
    }

    // Conservative variant: GO unless STOP wins by at least `margin`.
    // margin=0 reduces to predict_go; larger margin biases toward GO.
    bool predict_go_with_margin(const float* x, float margin) const {
        float logits[2];
        forward(x, logits);
        return logits[1] >= logits[0] - margin;
    }

private:
    bool loaded_ = false;
    int in_ = 0, h1_ = 0, h2_ = 0, out_ = 0;
    std::vector<float> W0_, b0_, W1_, b1_, W2_, b2_;
};

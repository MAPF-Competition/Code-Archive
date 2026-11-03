#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rovnou {

struct CompassWindow {
    std::uint32_t window = 0;
    std::uint32_t done = 0;
};

class CompletionCompass {
  public:
    CompletionCompass with_window(std::uint32_t window,
                                  std::uint32_t done) const {
        CompletionCompass next = *this;
        next.windows_.push_back(CompassWindow{window, done});
        return next;
    }

    std::uint32_t cumulative_done() const {
        std::uint32_t total = 0;
        for (const CompassWindow& window : windows_) total += window.done;
        return total;
    }

    std::uint32_t latest_done() const {
        return windows_.empty() ? 0U : windows_.back().done;
    }

    const std::vector<CompassWindow>& windows() const { return windows_; }

  private:
    std::vector<CompassWindow> windows_;
};

struct BetweenKPoint {
    int k_active = 0;
    float offline_delta = 0.0F;
    float compass_delta = 0.0F;
};

struct BetweenKCalibration {
    int comparable_pairs = 0;
    int sign_matches = 0;
    float sign_match_rate = 0.0F;
    float spearman_rho = 0.0F;
    bool pass = false;
};

class CompassCalibration {
  public:
    static BetweenKCalibration evaluate(const std::vector<BetweenKPoint>& points) {
        BetweenKCalibration result;
        result.comparable_pairs = static_cast<int>(points.size());
        if (points.empty()) return result;

        for (const BetweenKPoint& point : points) {
            if (same_sign(point.offline_delta, point.compass_delta)) {
                ++result.sign_matches;
            }
        }
        result.sign_match_rate =
            static_cast<float>(result.sign_matches) /
            static_cast<float>(result.comparable_pairs);
        result.spearman_rho = spearman(points);
        result.pass = result.sign_match_rate >= 0.80F &&
                      result.spearman_rho >= 0.60F;
        return result;
    }

  private:
    static bool same_sign(float a, float b) {
        if (a == 0.0F || b == 0.0F) return a == b;
        return (a > 0.0F) == (b > 0.0F);
    }

    static std::vector<float> ranks(const std::vector<float>& values) {
        std::vector<int> order(values.size());
        for (size_t i = 0; i < order.size(); ++i) {
            order[i] = static_cast<int>(i);
        }
        std::sort(order.begin(), order.end(), [&](int lhs, int rhs) {
            if (values[static_cast<size_t>(lhs)] ==
                values[static_cast<size_t>(rhs)]) {
                return lhs < rhs;
            }
            return values[static_cast<size_t>(lhs)] <
                   values[static_cast<size_t>(rhs)];
        });

        std::vector<float> out(values.size(), 0.0F);
        for (size_t rank = 0; rank < order.size(); ++rank) {
            out[static_cast<size_t>(order[rank])] = static_cast<float>(rank);
        }
        return out;
    }

    static float spearman(const std::vector<BetweenKPoint>& points) {
        std::vector<float> offline;
        std::vector<float> compass;
        offline.reserve(points.size());
        compass.reserve(points.size());
        for (const BetweenKPoint& point : points) {
            offline.push_back(point.offline_delta);
            compass.push_back(point.compass_delta);
        }
        return pearson(ranks(offline), ranks(compass));
    }

    static float pearson(const std::vector<float>& xs,
                         const std::vector<float>& ys) {
        if (xs.size() != ys.size() || xs.size() < 2) return 0.0F;
        float x_mean = 0.0F;
        float y_mean = 0.0F;
        for (size_t i = 0; i < xs.size(); ++i) {
            x_mean += xs[i];
            y_mean += ys[i];
        }
        x_mean /= static_cast<float>(xs.size());
        y_mean /= static_cast<float>(ys.size());

        float numerator = 0.0F;
        float x_denominator = 0.0F;
        float y_denominator = 0.0F;
        for (size_t i = 0; i < xs.size(); ++i) {
            const float x = xs[i] - x_mean;
            const float y = ys[i] - y_mean;
            numerator += x * y;
            x_denominator += x * x;
            y_denominator += y * y;
        }
        const float denominator = std::sqrt(x_denominator * y_denominator);
        return denominator == 0.0F ? 0.0F : numerator / denominator;
    }
};

}  // namespace rovnou

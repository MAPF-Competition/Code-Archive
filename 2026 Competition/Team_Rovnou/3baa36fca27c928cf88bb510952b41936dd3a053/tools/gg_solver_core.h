#pragma once

#include <algorithm>
#include <cctype>
#include <fstream>
#include <stdexcept>
#include <string>

namespace LorrGgSolver {

inline std::string read_text_file(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open " + path);
    return std::string((std::istreambuf_iterator<char>(in)),
                       std::istreambuf_iterator<char>());
}

inline long long read_integer_after_key(const std::string& text,
                                        const std::string& key) {
    const std::string needle = "\"" + key + "\"";
    std::size_t pos = text.find(needle);
    if (pos == std::string::npos) pos = text.find(key);
    if (pos == std::string::npos) {
        throw std::runtime_error("missing key " + key);
    }
    pos = text.find_first_of("-0123456789", pos + key.size());
    if (pos == std::string::npos) {
        throw std::runtime_error("missing integer value for " + key);
    }
    bool neg = false;
    if (text[pos] == '-') {
        neg = true;
        ++pos;
    }
    long long value = 0;
    bool any = false;
    while (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos]))) {
        any = true;
        value = value * 10 + (text[pos] - '0');
        ++pos;
    }
    if (!any) throw std::runtime_error("bad integer value for " + key);
    return neg ? -value : value;
}

inline long long read_num_task_finished(const std::string& result_json_path) {
    return read_integer_after_key(read_text_file(result_json_path),
                                  "numTaskFinished");
}

inline long long read_usage_sum_squares(const std::string& usage_path) {
    return read_integer_after_key(read_text_file(usage_path), "sumSquares");
}

// NMS graph_guidance_solver scoring: finished_tasks - 5 * s where s is the
// per-cell per-step normalised sum of squared edge usage. The normalisation
// is load-bearing: raw sumSquares is ~1e5-1e6 while tasks are ~1e2-1e3, so
// without it the SA optimises congestion only and accepts task regressions.
inline double full_score(long long num_task_finished,
                         long long usage_sum_squares,
                         long long cells,
                         long long steps) {
    const double denom =
        static_cast<double>(cells > 1 ? cells - 1 : 1) *
        static_cast<double>(steps > 0 ? steps : 1);
    return static_cast<double>(num_task_finished) -
           5.0 * (static_cast<double>(usage_sum_squares) / denom);
}

inline double nms_accept_probability(double best_score, double candidate_score) {
    if (candidate_score >= best_score) return 1.0;
    const double denom = best_score - candidate_score + 1.0;
    if (denom <= 0.0) return 1.0;
    return std::min(1.0, 5.0 / denom);
}

}  // namespace LorrGgSolver

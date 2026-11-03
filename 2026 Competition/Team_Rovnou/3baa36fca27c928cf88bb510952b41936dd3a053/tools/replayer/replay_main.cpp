// T3 replayer driver (docs/MICROSCOPE_PLAN.md §5): connects the deterministic
// replayer to a real recording -- the microscope exec-layer trace (LORR_TRACE_*
// JSONL). Validates capability A on recorded data: derive each agent's per-tick
// action from its recorded pose stream, replay it through the deterministic
// forward model, and confirm it reproduces the recording exactly. A mismatch
// means the recording is missing state.
//
//   tools/replayer/replay <trace.jsonl> <cols> <rows>
//
// dev-only; not part of the submission binary.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "replayer.h"

using namespace DPFork::Replay;

// Extract the integer value of "key":N from a JSONL line (fixed trace format).
static bool jint(const std::string& s, const char* key, int& out) {
    const std::string k = std::string("\"") + key + "\":";
    const auto p = s.find(k);
    if (p == std::string::npos) return false;
    out = std::atoi(s.c_str() + p + k.size());
    return true;
}

// The per-tick action that carries pose a -> pose b (b is the next recorded pose
// for the same agent). Mid-action ticks (pose unchanged) read as W, so the
// instant-move model reproduces the framework's multi-tick timing.
static Act derive(const Pose& a, const Pose& b) {
    if (a.loc != b.loc) return Act::FW;
    if (b.ori == (a.ori + 1) % 4) return Act::CR;
    if (b.ori == (a.ori + 3) % 4) return Act::CCR;
    return Act::W;
}

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: replay <trace.jsonl> <cols> <rows>\n");
        return 2;
    }
    const int cols = std::atoi(argv[2]);
    const int rows = std::atoi(argv[3]);

    // agent -> ordered (tick -> pose) from the exec layer.
    std::map<int, std::map<int, Pose>> poses;
    std::ifstream in(argv[1]);
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", argv[1]);
        return 2;
    }
    std::string line;
    while (std::getline(in, line)) {
        if (line.find("\"layer\":\"exec\"") == std::string::npos) continue;
        int tick, agent, x, y, ori;
        if (jint(line, "tick", tick) && jint(line, "agent", agent) &&
            jint(line, "x", x) && jint(line, "y", y) && jint(line, "ori", ori)) {
            poses[agent][tick] = Pose{y * cols + x, ori};
        }
    }

    int agents = 0, ok = 0, mismatch = 0;
    long long total_ticks = 0;
    for (const auto& [agent, series] : poses) {
        if (series.size() < 2) continue;
        ++agents;
        // Build the pose vector + derived action stream in recorded tick order.
        std::vector<Pose> rec;
        rec.reserve(series.size());
        for (const auto& [t, p] : series) rec.push_back(p);
        std::vector<Act> acts;
        acts.reserve(rec.size() - 1);
        for (std::size_t i = 1; i < rec.size(); ++i)
            acts.push_back(derive(rec[i - 1], rec[i]));
        // Capability A: replay must reproduce the recorded poses exactly.
        std::vector<Pose> rep = replay_agent(rec.front(), acts, cols, rows);
        total_ticks += static_cast<long long>(rec.size());
        bool agent_ok = rep.size() == rec.size();
        for (std::size_t i = 0; agent_ok && i < rec.size(); ++i)
            if (rep[i].loc != rec[i].loc || rep[i].ori != rec[i].ori)
                agent_ok = false;
        if (agent_ok) ++ok; else ++mismatch;
    }

    std::printf("[REPLAY] agents=%d reproduced=%d mismatch=%d ticks=%lld\n",
                agents, ok, mismatch, total_ticks);
    std::printf("[REPLAY] capability-A fidelity: %.1f%%\n",
                agents ? 100.0 * ok / agents : 0.0);
    return mismatch == 0 ? 0 : 1;
}

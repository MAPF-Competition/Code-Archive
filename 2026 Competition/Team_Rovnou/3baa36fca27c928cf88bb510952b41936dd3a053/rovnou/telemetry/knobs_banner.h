#pragma once
#include <sstream>
#include <string>

#include "../core/episode_config.h"

namespace rovnou {

struct KnobsBanner {
    static std::string render(const EpisodeConfig& config) {
        std::ostringstream out;
        out << "[Knobs] rovnou=" << (config.enabled ? "on" : "off");
        out << " mode=" << mode_name(config.mode);
        out << " slow=" << onoff(config.enable_slow);
        out << " mid=" << onoff(config.enable_mid);
        out << " fast=" << onoff(config.enable_fast);
        out << " exec=" << onoff(config.enable_exec);
        out << " window=" << onoff(config.enable_window_layer);
        out << " ori_h=" << onoff(config.enable_ori_h);
        out << " deadline=" << onoff(config.enable_deadline);
        out << " kstar_init=" << config.kstar_init;
        out << " push_bound=" << config.push_bound;
        out << " burst_threads=" << config.burst_threads;
        out << " flow_threads=" << config.flow_threads;
        out << " flow_batch=" << config.flow_batch;
        out << " deadline_units_per_ms=" << config.deadline_units_per_ms;
        return out.str();
    }

  private:
    static const char* onoff(bool value) {
        return value ? "on" : "off";
    }

    static const char* mode_name(EpisodeMode mode) {
        switch (mode) {
            case EpisodeMode::kNull:
                return "null";
            case EpisodeMode::kShadow:
                return "shadow";
            case EpisodeMode::kLive:
                return "live";
        }
        return "live";
    }
};

}  // namespace rovnou

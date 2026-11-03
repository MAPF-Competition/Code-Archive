#include <utils/config.hpp>

#include <environment/info.hpp>
#include <utils/log.hpp>

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>


namespace straple {
namespace config {
namespace {

[[nodiscard]] std::string trim(const std::string &s) {
    size_t i = 0;
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) {
        i++;
    }
    size_t j = s.size();
    while (j > i && (s[j - 1] == ' ' || s[j - 1] == '\t')) {
        j--;
    }
    return s.substr(i, j - i);
}

[[nodiscard]] double parse_positive_double_env(const char *name, double fallback) {
    const char *raw = std::getenv(name);
    double value = fallback;
    const char *source = "default (kDefaults)";
    if (raw != nullptr && raw[0] != '\0') {
        const std::string tok = trim(raw);
        char *endp = nullptr;
        const double parsed = std::strtod(tok.c_str(), &endp);
        if (endp != tok.c_str() && *endp == '\0' && parsed > 0.0) {
            value = parsed;
            source = name;
        } else {
            LOG(GENERAL, WARN, "[straple_config] warning: ", name, "=\"", tok,
                "\" is not a positive number; using default ", fallback);
        }
    }
    LOG(GENERAL, INFO, "[straple_config] ", name, " resolved to ", value,
        " (source=", source, ")");
    return value;
}

[[nodiscard]] double parse_nonneg_double_env(const char *name, double fallback) {
    const char *raw = std::getenv(name);
    double value = fallback;
    const char *source = "default (kDefaults)";
    if (raw != nullptr && raw[0] != '\0') {
        const std::string tok = trim(raw);
        char *endp = nullptr;
        const double parsed = std::strtod(tok.c_str(), &endp);
        if (endp != tok.c_str() && *endp == '\0' && parsed >= 0.0) {
            value = parsed;
            source = name;
        } else {
            LOG(GENERAL, WARN, "[straple_config] warning: ", name, "=\"", tok,
                "\" is not a non-negative number; using default ", fallback);
        }
    }
    LOG(GENERAL, INFO, "[straple_config] ", name, " resolved to ", value,
        " (source=", source, ")");
    return value;
}

[[nodiscard]] double parse_double_env(const char *name, double fallback) {
    const char *raw = std::getenv(name);
    double value = fallback;
    const char *source = "default (kDefaults)";
    if (raw != nullptr && raw[0] != '\0') {
        const std::string tok = trim(raw);
        char *endp = nullptr;
        const double parsed = std::strtod(tok.c_str(), &endp);
        if (endp != tok.c_str() && *endp == '\0') {
            value = parsed;
            source = name;
        } else {
            LOG(GENERAL, WARN, "[straple_config] warning: ", name, "=\"", tok,
                "\" is not a number; using default ", fallback);
        }
    }
    LOG(GENERAL, INFO, "[straple_config] ", name, " resolved to ", value,
        " (source=", source, ")");
    return value;
}

[[nodiscard]] PredictDelayModel string_to_predict_delay_model(const std::string &s) {
    if (s == "PESSIMISTIC") {
        return PredictDelayModel::PESSIMISTIC;
    }
    if (s == "OPTIMISTIC") {
        return PredictDelayModel::OPTIMISTIC;
    }
    if (s == "SMART") {
        return PredictDelayModel::SMART;
    }
    return PredictDelayModel::NUM;
}

[[nodiscard]] std::string predict_delay_model_to_string(PredictDelayModel m) {
    switch (m) {
        case PredictDelayModel::PESSIMISTIC: {
            return "PESSIMISTIC";
        }
        case PredictDelayModel::OPTIMISTIC: {
            return "OPTIMISTIC";
        }
        case PredictDelayModel::SMART: {
            return "SMART";
        }
        case PredictDelayModel::NUM: {
            return "NUM";
        }
    }
    return "NUM";
}

[[nodiscard]] OpWeightAggType string_to_op_weight_agg_type(const std::string &s) {
    if (s == "SUM") {
        return OpWeightAggType::SUM;
    }
    if (s == "AVG") {
        return OpWeightAggType::AVG;
    }
    if (s == "MAX") {
        return OpWeightAggType::MAX;
    }
    if (s == "FIRST") {
        return OpWeightAggType::FIRST;
    }
    if (s == "LAST") {
        return OpWeightAggType::LAST;
    }
    if (s == "DISCOUNTED") {
        return OpWeightAggType::DISCOUNTED;
    }
    return OpWeightAggType::NUM;
}

[[nodiscard]] std::string op_weight_agg_type_to_string(OpWeightAggType t) {
    switch (t) {
        case OpWeightAggType::SUM: {
            return "SUM";
        }
        case OpWeightAggType::AVG: {
            return "AVG";
        }
        case OpWeightAggType::MAX: {
            return "MAX";
        }
        case OpWeightAggType::FIRST: {
            return "FIRST";
        }
        case OpWeightAggType::LAST: {
            return "LAST";
        }
        case OpWeightAggType::DISCOUNTED: {
            return "DISCOUNTED";
        }
        default: {
            return "INVALID_OpWeightAggType";
        }
    }
}

[[nodiscard]] TrafficMode string_to_traffic_mode(const std::string &s) {
    if (s == "HEADON") {
        return TrafficMode::HEADON;
    }
    if (s == "TRAIL") {
        return TrafficMode::TRAIL;
    }
    if (s == "BOTH") {
        return TrafficMode::BOTH;
    }
    return TrafficMode::NUM;
}

[[nodiscard]] std::string traffic_mode_to_string(TrafficMode t) {
    switch (t) {
        case TrafficMode::HEADON: {
            return "HEADON";
        }
        case TrafficMode::TRAIL: {
            return "TRAIL";
        }
        case TrafficMode::BOTH: {
            return "BOTH";
        }
        default: {
            return "INVALID_TrafficMode";
        }
    }
}

[[nodiscard]] uint32_t parse_positive_uint_env(const char *name, uint32_t fallback) {
    const char *raw = std::getenv(name);
    uint32_t value = fallback;
    const char *source = "default (kDefaults)";
    if (raw != nullptr && raw[0] != '\0') {
        const std::string tok = trim(raw);
        char *endp = nullptr;
        const long parsed = std::strtol(tok.c_str(), &endp, 10);
        if (endp != tok.c_str() && *endp == '\0' && parsed > 0) {
            value = static_cast<uint32_t>(parsed);
            source = name;
        } else {
            LOG(GENERAL, WARN, "[straple_config] warning: ", name, "=\"", tok,
                "\" is not a positive integer; using default ", fallback);
        }
    }
    LOG(GENERAL, INFO, "[straple_config] ", name, " resolved to ", value,
        " (source=", source, ")");
    return value;
}

// 0/1/false/true/yes/no/on/off → bool. Любое другое значение печатает
// warning и оставляет fallback.
[[nodiscard]] bool parse_bool_env(const char *name, bool fallback) {
    const char *raw = std::getenv(name);
    bool value = fallback;
    const char *source = "default (kDefaults)";
    if (raw != nullptr && raw[0] != '\0') {
        const std::string tok = trim(raw);
        // case-insensitive
        std::string lower = tok;
        for (char &c : lower) {
            if (c >= 'A' && c <= 'Z') {
                c = static_cast<char>(c + ('a' - 'A'));
            }
        }
        if (lower == "1" || lower == "true" || lower == "yes" || lower == "on"
            || lower == "enable") {
            value = true;
            source = name;
        } else if (lower == "0" || lower == "false" || lower == "no" || lower == "off"
                   || lower == "disable") {
            value = false;
            source = name;
        } else {
            LOG(GENERAL, WARN, "[straple_config] warning: ", name, "=\"", tok,
                "\" is not a boolean (0/1/true/false/yes/no/on/off/enable/disable); using default ",
                (fallback ? "true" : "false"));
        }
    }
    LOG(GENERAL, INFO, "[straple_config] ", name, " resolved to ", (value ? "true" : "false"),
        " (source=", source, ")");
    return value;
}

[[nodiscard]] uint32_t parse_nonneg_uint_env(const char *name, uint32_t fallback) {
    const char *raw = std::getenv(name);
    uint32_t value = fallback;
    const char *source = "default (kDefaults)";
    if (raw != nullptr && raw[0] != '\0') {
        const std::string tok = trim(raw);
        char *endp = nullptr;
        const long parsed = std::strtol(tok.c_str(), &endp, 10);
        if (endp != tok.c_str() && *endp == '\0' && parsed >= 0) {
            value = static_cast<uint32_t>(parsed);
            source = name;
        } else {
            LOG(GENERAL, WARN, "[straple_config] warning: ", name, "=\"", tok,
                "\" is not a non-negative integer; using default ", fallback);
        }
    }
    LOG(GENERAL, INFO, "[straple_config] ", name, " resolved to ", value,
        " (source=", source, ")");
    return value;
}

template <typename T, typename Parse, typename Stringify>
[[nodiscard]] T parse_enum_env(const char *name, T fallback, Parse parse, Stringify stringify) {
    const char *raw = std::getenv(name);
    T value = fallback;
    const char *source = "default (kDefaults)";
    if (raw != nullptr && raw[0] != '\0') {
        const std::string tok = trim(raw);
        const T parsed = parse(tok);
        if (parsed != T::NUM) {
            value = parsed;
            source = name;
        } else {
            LOG(GENERAL, WARN, "[straple_config] warning: ", name, "=\"", tok,
                "\" is not a valid value; using default ", stringify(fallback));
        }
    }
    LOG(GENERAL, INFO, "[straple_config] ", name, " resolved to ", stringify(value),
        " (source=", source, ")");
    return value;
}

[[nodiscard]] Config build_from_env() {
    Config cfg = kDefaults;
    // Трек-профиль — ДО индивидуальных LORR_*: переводит planner/scheduler/
    // executor/guidance в связку трека, затем явные env ниже переопределяют.
    if (const char *track_env = std::getenv("LORR_TRACK"); track_env != nullptr && track_env[0] != '\0') {
        cfg.track = string_to_track(track_env);
    }
    apply_track_profile(cfg);
    cfg.planner.type     = parse_enum_env("LORR_PLANNER",      cfg.planner.type,    string_to_planner_type,        planner_type_to_string);
    cfg.planner.mode     = parse_enum_env("LORR_PLANNER_MODE", cfg.planner.mode,    string_to_planner_mode,        planner_mode_to_string);
    // LEAD_STEP lead X (-1 = не задан → action_cost ≡ STEP; допустим 0 = SYNC-эквивалент,
    // поэтому не parse_nonneg_uint_env с его отбраковкой сентинела).
    if (const char *lead_env = std::getenv("LORR_STEP_LEAD_TICKS");
            lead_env != nullptr && lead_env[0] != '\0') {
        cfg.planner.step_lead_ticks = std::atoi(lead_env);
        LOG(GENERAL, INFO, "[straple_config] LORR_STEP_LEAD_TICKS resolved to ",
            cfg.planner.step_lead_ticks, " (source=LORR_STEP_LEAD_TICKS)");
    }
    cfg.scheduler.type   = parse_enum_env("LORR_SCHEDULER",    cfg.scheduler.type,  string_to_scheduler_type,      scheduler_type_to_string);
    cfg.scheduler.mode   = parse_enum_env("LORR_SCHEDULER_MODE", cfg.scheduler.mode, string_to_scheduler_mode,     scheduler_mode_to_string);
    cfg.guidance.type    = parse_enum_env("LORR_GUIDANCE",     cfg.guidance.type,   string_to_graph_guidance_type, graph_guidance_type_to_string);
    cfg.priority_field.type = parse_enum_env("LORR_PRIORITY_FIELD", cfg.priority_field.type, string_to_priority_field_type, priority_field_type_to_string);
    cfg.executor.type    = parse_enum_env("LORR_EXECUTOR",     cfg.executor.type,   string_to_executor_type,       executor_type_to_string);

    cfg.planner.epibt.depth                       = parse_positive_uint_env("LORR_EPIBT_DEPTH",                  cfg.planner.epibt.depth);
    cfg.planner.epibt.revisit                     = parse_positive_uint_env("LORR_EPIBT_REVISIT",                cfg.planner.epibt.revisit);
    cfg.planner.epibt.op_weight_lambda            = parse_nonneg_double_env("LORR_MSEPIBTX_OP_WEIGHT_LAMBDA",    cfg.planner.epibt.op_weight_lambda);
    cfg.planner.epibt.op_weight_agg               = parse_enum_env("LORR_MSEPIBTX_OP_WEIGHT_AGG", cfg.planner.epibt.op_weight_agg, string_to_op_weight_agg_type, op_weight_agg_type_to_string);
    cfg.planner.epibt.op_weight_gamma             = parse_nonneg_double_env("LORR_MSEPIBTX_OP_WEIGHT_GAMMA",     cfg.planner.epibt.op_weight_gamma);
    cfg.planner.epibt.traffic_lambda              = parse_nonneg_double_env("LORR_MSEPIBTX_TRAFFIC_LAMBDA",      cfg.planner.epibt.traffic_lambda);
    cfg.planner.epibt.traffic_decay               = parse_nonneg_double_env("LORR_MSEPIBTX_TRAFFIC_DECAY",       cfg.planner.epibt.traffic_decay);
    cfg.planner.epibt.traffic_mode                = parse_enum_env("LORR_MSEPIBTX_TRAFFIC_MODE", cfg.planner.epibt.traffic_mode, string_to_traffic_mode, traffic_mode_to_string);
    cfg.planner.epibt.tflow_lambda                = parse_nonneg_double_env("LORR_MSEPIBTX_TFLOW_LAMBDA",            cfg.planner.epibt.tflow_lambda);
    cfg.planner.epibt.tflow_prefix                = parse_nonneg_uint_env  ("LORR_MSEPIBTX_TFLOW_PREFIX",            cfg.planner.epibt.tflow_prefix);
    cfg.planner.epibt.tflow_iter_multiplier       = parse_nonneg_uint_env  ("LORR_MSEPIBTX_TFLOW_ITER_MULTIPLIER",   cfg.planner.epibt.tflow_iter_multiplier);
    cfg.planner.epibt.tflow_congestion_weight     = parse_nonneg_uint_env  ("LORR_MSEPIBTX_TFLOW_CONGESTION_WEIGHT", cfg.planner.epibt.tflow_congestion_weight);
    cfg.planner.epibt.tflow_edge_congestion_weight = parse_nonneg_uint_env ("LORR_MSEPIBTX_TFLOW_EDGE_CONGESTION_WEIGHT", cfg.planner.epibt.tflow_edge_congestion_weight);
    cfg.planner.epibt.tflow_use_hm_heuristic       = parse_bool_env        ("LORR_MSEPIBTX_TFLOW_USE_HM_HEURISTIC",       cfg.planner.epibt.tflow_use_hm_heuristic);
    cfg.planner.epibt.tflow_multiplicative_cost    = parse_bool_env        ("LORR_MSEPIBTX_TFLOW_MULTIPLICATIVE_COST",    cfg.planner.epibt.tflow_multiplicative_cost);
    cfg.planner.epibt.tflow_deadline_ms           = parse_nonneg_uint_env  ("LORR_MSEPIBTX_TFLOW_DEADLINE_MS",       cfg.planner.epibt.tflow_deadline_ms);
    cfg.planner.epibt.tflow_recompute_every       = parse_positive_uint_env("LORR_MSEPIBTX_TFLOW_RECOMPUTE_EVERY",   cfg.planner.epibt.tflow_recompute_every);
    cfg.planner.epibt.tflow_off_path_lambda       = parse_nonneg_double_env("LORR_MSEPIBTX_TFLOW_OFF_PATH_LAMBDA",   cfg.planner.epibt.tflow_off_path_lambda);
    cfg.planner.epibt.tflow_off_path_cap          = parse_nonneg_uint_env  ("LORR_MSEPIBTX_TFLOW_OFF_PATH_CAP",      cfg.planner.epibt.tflow_off_path_cap);
    cfg.planner.epibt.tflow_replace_hm            = parse_bool_env         ("LORR_MSEPIBTX_TFLOW_REPLACE_HM",        cfg.planner.epibt.tflow_replace_hm);
    cfg.planner.epibt.tflow_guide                 = parse_bool_env         ("LORR_EPIBTX_TFLOW_GUIDE",               cfg.planner.epibt.tflow_guide);
    cfg.planner.epibt.tflow_guide_lambda          = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_GUIDE_LAMBDA",        cfg.planner.epibt.tflow_guide_lambda);
    cfg.planner.epibt.tflow_guide_mode            = parse_nonneg_uint_env  ("LORR_EPIBTX_TFLOW_GUIDE_MODE",          cfg.planner.epibt.tflow_guide_mode);
    // Верхнеуровневый тумблер TrafficFlow follow-the-flow — зеркало LORR_GUIDANCE.
    // LORR_TRAFFIC_FLOW=ENABLE включает русло-гид с дефолтным reward (0.5); DISABLE
    // или unset (default) — выключен, фоновый поток не стартует, флагман байт-в-байт.
    // Читается ДО специфичных LORR_EPIBTX_TFLOW_* — те переопределяют тонкую настройку.
    if (const char *traffic_flow_raw = std::getenv("LORR_TRAFFIC_FLOW");
        traffic_flow_raw != nullptr && traffic_flow_raw[0] != '\0') {
        cfg.planner.epibt.tflow_follow =
                parse_bool_env("LORR_TRAFFIC_FLOW", cfg.planner.epibt.tflow_follow);
        if (cfg.planner.epibt.tflow_follow
            && cfg.planner.epibt.tflow_reward_lambda <= 0.0) {
            cfg.planner.epibt.tflow_reward_lambda = 0.5;
        }
    }
    cfg.planner.epibt.tflow_follow                = parse_bool_env         ("LORR_EPIBTX_TFLOW_FOLLOW",              cfg.planner.epibt.tflow_follow);
    cfg.planner.epibt.tflow_reward_lambda         = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_REWARD_LAMBDA",       cfg.planner.epibt.tflow_reward_lambda);
    cfg.planner.epibt.tflow_penalty_lambda        = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_PENALTY_LAMBDA",      cfg.planner.epibt.tflow_penalty_lambda);
    cfg.planner.epibt.tflow_free_radius           = parse_nonneg_uint_env  ("LORR_EPIBTX_TFLOW_FREE_RADIUS",         cfg.planner.epibt.tflow_free_radius);
    cfg.planner.epibt.tflow_follow_penalty_cap    = parse_nonneg_uint_env  ("LORR_EPIBTX_TFLOW_FOLLOW_PENALTY_CAP",  cfg.planner.epibt.tflow_follow_penalty_cap);
    cfg.planner.epibt.tflow_follow_lookahead      = parse_nonneg_uint_env  ("LORR_EPIBTX_TFLOW_FOLLOW_LOOKAHEAD",    cfg.planner.epibt.tflow_follow_lookahead);
    cfg.planner.epibt.tflow_follow_use_dhm        = parse_bool_env         ("LORR_EPIBTX_TFLOW_FOLLOW_USE_DHM",      cfg.planner.epibt.tflow_follow_use_dhm);
    cfg.planner.epibt.tflow_follow_bg_min_period_ms = parse_nonneg_uint_env("LORR_EPIBTX_TFLOW_FOLLOW_BG_MIN_PERIOD_MS", cfg.planner.epibt.tflow_follow_bg_min_period_ms);
    cfg.planner.epibt.tflow_penalty_connectivity_scale = parse_bool_env("LORR_EPIBTX_TFLOW_PENALTY_CONNECTIVITY_SCALE", cfg.planner.epibt.tflow_penalty_connectivity_scale);
    cfg.planner.epibt.tflow_follow_trace          = parse_bool_env         ("LORR_EPIBTX_TFLOW_TRACE",               cfg.planner.epibt.tflow_follow_trace);
    cfg.planner.epibt.tflow_connectivity_radius     = parse_nonneg_uint_env("LORR_EPIBTX_TFLOW_CONNECTIVITY_RADIUS",  cfg.planner.epibt.tflow_connectivity_radius);
    cfg.planner.epibt.tflow_congestion_penalty_lambda = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA", cfg.planner.epibt.tflow_congestion_penalty_lambda);
    cfg.planner.epibt.tflow_presence              = parse_bool_env         ("LORR_EPIBTX_TFLOW_PRESENCE",            cfg.planner.epibt.tflow_presence);
    cfg.planner.epibt.tflow_presence_decay        = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_PRESENCE_DECAY",      cfg.planner.epibt.tflow_presence_decay);
    cfg.planner.epibt.tflow_presence_radius       = parse_nonneg_uint_env  ("LORR_EPIBTX_TFLOW_PRESENCE_RADIUS",     cfg.planner.epibt.tflow_presence_radius);
    cfg.planner.epibt.tflow_presence_falloff      = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_PRESENCE_FALLOFF",    cfg.planner.epibt.tflow_presence_falloff);
    cfg.planner.epibt.tflow_presence_deposit      = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_PRESENCE_DEPOSIT",    cfg.planner.epibt.tflow_presence_deposit);
    cfg.planner.epibt.tflow_presence_weight       = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_PRESENCE_WEIGHT",     cfg.planner.epibt.tflow_presence_weight);
    cfg.planner.epibt.tflow_build_traffic         = parse_bool_env         ("LORR_EPIBTX_TFLOW_BUILD_TRAFFIC",       cfg.planner.epibt.tflow_build_traffic);
    cfg.planner.epibt.tflow_traffic_weight        = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_TRAFFIC_WEIGHT",      cfg.planner.epibt.tflow_traffic_weight);
    cfg.planner.epibt.tflow_traffic_penalty_lambda = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_TRAFFIC_PENALTY_LAMBDA", cfg.planner.epibt.tflow_traffic_penalty_lambda);
    cfg.planner.epibt.tflow_frank_wolfe           = parse_bool_env         ("LORR_EPIBTX_TFLOW_FRANK_WOLFE",         cfg.planner.epibt.tflow_frank_wolfe);
    cfg.planner.epibt.tflow_bad                   = parse_bool_env         ("LORR_EPIBTX_TFLOW_BAD",                 cfg.planner.epibt.tflow_bad);
    cfg.planner.epibt.tflow_bad_decay             = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_BAD_DECAY",           cfg.planner.epibt.tflow_bad_decay);
    cfg.planner.epibt.tflow_bad_radius            = parse_nonneg_uint_env  ("LORR_EPIBTX_TFLOW_BAD_RADIUS",          cfg.planner.epibt.tflow_bad_radius);
    cfg.planner.epibt.tflow_bad_falloff           = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_BAD_FALLOFF",         cfg.planner.epibt.tflow_bad_falloff);
    cfg.planner.epibt.tflow_bad_deposit           = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_BAD_DEPOSIT",         cfg.planner.epibt.tflow_bad_deposit);
    cfg.planner.epibt.tflow_bad_weight            = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_BAD_WEIGHT",          cfg.planner.epibt.tflow_bad_weight);
    cfg.planner.epibt.tflow_bad_penalty_lambda    = parse_nonneg_double_env("LORR_EPIBTX_TFLOW_BAD_PENALTY_LAMBDA",  cfg.planner.epibt.tflow_bad_penalty_lambda);
    cfg.planner.epibt.tflow_congestion_exclude_random = parse_bool_env     ("LORR_EPIBTX_TFLOW_CONGESTION_EXCLUDE_RANDOM", cfg.planner.epibt.tflow_congestion_exclude_random);
    cfg.planner.epibt.tflow_dump                  = parse_bool_env         ("LORR_TFLOW_DUMP",                       cfg.planner.epibt.tflow_dump);
    cfg.planner.epibt.tflow_presence_rebuild_cap  = parse_nonneg_uint_env  ("LORR_EPIBTX_TFLOW_PRESENCE_REBUILD_CAP", cfg.planner.epibt.tflow_presence_rebuild_cap);
    cfg.planner.epibt.tflow_dump_field            = parse_bool_env         ("LORR_TFLOW_DUMP_FIELD",                 cfg.planner.epibt.tflow_dump_field);
    cfg.planner.epibt.multi_conflict              = parse_bool_env         ("LORR_EPIBTX_MULTI_CONFLICT",            cfg.planner.epibt.multi_conflict);
    cfg.planner.epibt.multi_max_deps              = parse_positive_uint_env("LORR_EPIBTX_MULTI_MAX_DEPS",            cfg.planner.epibt.multi_max_deps);
    cfg.planner.epibt.multi_max_attempts          = parse_positive_uint_env("LORR_EPIBTX_MULTI_MAX_ATTEMPTS",        cfg.planner.epibt.multi_max_attempts);
    cfg.planner.pepibtx_lns2.threads             = parse_nonneg_uint_env  ("LORR_PEPIBTX_LNS2_THREADS",          cfg.planner.pepibtx_lns2.threads);
    cfg.planner.pepibtx_lns2.alns                = parse_bool_env         ("LORR_PEPIBTX_ALNS",                  cfg.planner.pepibtx_lns2.alns);
    cfg.planner.epibtx.enable_delay_handling      = parse_bool_env         ("LORR_EPIBTX_DELAY_HANDLING",          cfg.planner.epibtx.enable_delay_handling);
    cfg.planner.epibtx.delay_wait_prefix          = parse_nonneg_uint_env  ("LORR_EPIBTX_DELAY_WAIT_PREFIX",       cfg.planner.epibtx.delay_wait_prefix);
    cfg.planner.epibtx.delay_wait_prefix_adaptive = parse_bool_env         ("LORR_EPIBTX_DELAY_WAIT_PREFIX_ADAPTIVE", cfg.planner.epibtx.delay_wait_prefix_adaptive);
    cfg.planner.epibtx.allow_trailing_turns       = parse_bool_env         ("LORR_EPIBTX_ALLOW_TRAILING_TURNS",    cfg.planner.epibtx.allow_trailing_turns);
    cfg.planner.epibtx.dist_compress_mode         = parse_nonneg_uint_env  ("LORR_EPIBTX_DIST_COMPRESS_MODE",      cfg.planner.epibtx.dist_compress_mode);
    cfg.planner.epibtx.dist_compress_scale        = parse_nonneg_double_env("LORR_EPIBTX_DIST_COMPRESS_SCALE",     cfg.planner.epibtx.dist_compress_scale);
    cfg.planner.epibtx.dist_compress_random_only  = parse_bool_env         ("LORR_EPIBTX_DIST_COMPRESS_RANDOM_ONLY", cfg.planner.epibtx.dist_compress_random_only);
    cfg.planner.epibtx.early_hit_bonus            = parse_nonneg_double_env("LORR_EPIBTX_EARLY_HIT_BONUS",         cfg.planner.epibtx.early_hit_bonus);
    cfg.planner.epibtx.hit_tail_mode              = std::min(parse_nonneg_uint_env("LORR_EPIBTX_HIT_TAIL_MODE",    cfg.planner.epibtx.hit_tail_mode), 4u);
    cfg.planner.epibtx.idle_tail_penalty          = parse_nonneg_double_env("LORR_EPIBTX_IDLE_TAIL_PENALTY",       cfg.planner.epibtx.idle_tail_penalty);
    cfg.planner.epibtx.f_streak_bonus             = parse_nonneg_double_env("LORR_EPIBTX_F_STREAK_BONUS",          cfg.planner.epibtx.f_streak_bonus);
    cfg.planner.epibtx.congestion_lambda          = parse_nonneg_double_env("LORR_EPIBTX_CONGESTION_LAMBDA",       cfg.planner.epibtx.congestion_lambda);
    cfg.planner.epibtx.congestion_decay           = parse_nonneg_double_env("LORR_EPIBTX_CONGESTION_DECAY",        cfg.planner.epibtx.congestion_decay);
    cfg.planner.epibtx.stuck_lambda               = parse_nonneg_double_env("LORR_EPIBTX_STUCK_LAMBDA",            cfg.planner.epibtx.stuck_lambda);
    cfg.planner.epibtx.stuck_decay                = parse_nonneg_double_env("LORR_EPIBTX_STUCK_DECAY",             cfg.planner.epibtx.stuck_decay);
    cfg.planner.epibtx.stuck_wait_weight          = parse_nonneg_double_env("LORR_EPIBTX_STUCK_WAIT_WEIGHT",       cfg.planner.epibtx.stuck_wait_weight);
    cfg.planner.epibtx.stuck_noprogress_weight    = parse_nonneg_double_env("LORR_EPIBTX_STUCK_NOPROGRESS_WEIGHT", cfg.planner.epibtx.stuck_noprogress_weight);
    cfg.planner.epibtx.stuck_random_only          = parse_bool_env         ("LORR_EPIBTX_STUCK_RANDOM_ONLY",       cfg.planner.epibtx.stuck_random_only);
    cfg.planner.epibtx.stuck_collect_mode         = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_COLLECT_MODE",      cfg.planner.epibtx.stuck_collect_mode);
    cfg.planner.epibtx.stuck_threshold            = parse_nonneg_double_env("LORR_EPIBTX_STUCK_THRESHOLD",         cfg.planner.epibtx.stuck_threshold);
    cfg.planner.epibtx.stuck_apply_mode           = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_APPLY_MODE",        cfg.planner.epibtx.stuck_apply_mode);
    cfg.planner.epibtx.stuck_signal_mode          = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_SIGNAL_MODE",       cfg.planner.epibtx.stuck_signal_mode);
    cfg.planner.epibtx.stuck_decay_mode           = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_DECAY_MODE",        cfg.planner.epibtx.stuck_decay_mode);
    cfg.planner.epibtx.stuck_add_mode             = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_ADD_MODE",          cfg.planner.epibtx.stuck_add_mode);
    cfg.planner.epibtx.stuck_cap                  = parse_nonneg_double_env("LORR_EPIBTX_STUCK_CAP",               cfg.planner.epibtx.stuck_cap);
    cfg.planner.epibtx.stuck_radius               = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_RADIUS",            cfg.planner.epibtx.stuck_radius);
    cfg.planner.epibtx.stuck_radius_falloff       = parse_nonneg_double_env("LORR_EPIBTX_STUCK_RADIUS_FALLOFF",    cfg.planner.epibtx.stuck_radius_falloff);
    cfg.planner.epibtx.stuck_streak_scale         = parse_nonneg_double_env("LORR_EPIBTX_STUCK_STREAK_SCALE",      cfg.planner.epibtx.stuck_streak_scale);
    cfg.planner.epibtx.stuck_streak_cap           = parse_nonneg_double_env("LORR_EPIBTX_STUCK_STREAK_CAP",        cfg.planner.epibtx.stuck_streak_cap);
    cfg.planner.epibtx.stuck_norm_mode            = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_NORM_MODE",         cfg.planner.epibtx.stuck_norm_mode);
    cfg.planner.epibtx.stuck_norm_ref             = parse_nonneg_double_env("LORR_EPIBTX_STUCK_NORM_REF",          cfg.planner.epibtx.stuck_norm_ref);
    cfg.planner.epibtx.stuck_path_mode            = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_PATH_MODE",         cfg.planner.epibtx.stuck_path_mode);
    cfg.planner.epibtx.stuck_post_compress        = parse_bool_env         ("LORR_EPIBTX_STUCK_POST_COMPRESS",     cfg.planner.epibtx.stuck_post_compress);
    cfg.planner.epibtx.stuck_spread_mode          = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_SPREAD_MODE",       cfg.planner.epibtx.stuck_spread_mode);
    cfg.planner.epibtx.stuck_spread_sigma         = parse_positive_double_env("LORR_EPIBTX_STUCK_SPREAD_SIGMA",    cfg.planner.epibtx.stuck_spread_sigma);
    cfg.planner.epibtx.stuck_spread_mass_normalize = parse_bool_env        ("LORR_EPIBTX_STUCK_SPREAD_MASS_NORMALIZE", cfg.planner.epibtx.stuck_spread_mass_normalize);
    cfg.planner.epibtx.dijkstra_lambda            = parse_nonneg_double_env("LORR_EPIBTX_DIJKSTRA_LAMBDA",         cfg.planner.epibtx.dijkstra_lambda);
    cfg.planner.epibtx.dijkstra_scale             = parse_nonneg_double_env("LORR_EPIBTX_DIJKSTRA_SCALE",          cfg.planner.epibtx.dijkstra_scale);
    cfg.planner.epibtx.dijkstra_recompute_every   = parse_positive_uint_env("LORR_EPIBTX_DIJKSTRA_RECOMPUTE_EVERY",cfg.planner.epibtx.dijkstra_recompute_every);
    cfg.planner.epibtx.dijkstra_max_targets       = parse_nonneg_uint_env  ("LORR_EPIBTX_DIJKSTRA_MAX_TARGETS",    cfg.planner.epibtx.dijkstra_max_targets);
    cfg.planner.epibtx.dijkstra_random_only       = parse_bool_env         ("LORR_EPIBTX_DIJKSTRA_RANDOM_ONLY",    cfg.planner.epibtx.dijkstra_random_only);
    cfg.planner.epibtx.dijkstra_budget_ms         = parse_nonneg_uint_env  ("LORR_EPIBTX_DIJKSTRA_BUDGET_MS",      cfg.planner.epibtx.dijkstra_budget_ms);
    cfg.planner.epibtx.dijkstra_recompute_after_solve = parse_bool_env     ("LORR_EPIBTX_DIJKSTRA_RECOMPUTE_AFTER_SOLVE", cfg.planner.epibtx.dijkstra_recompute_after_solve);
    cfg.planner.epibtx.dijkstra_apply_mode        = parse_nonneg_uint_env  ("LORR_EPIBTX_DIJKSTRA_APPLY_MODE",     cfg.planner.epibtx.dijkstra_apply_mode);
    cfg.planner.epibtx.dijkstra_excess_lambda     = parse_nonneg_double_env("LORR_EPIBTX_DIJKSTRA_EXCESS_LAMBDA",  cfg.planner.epibtx.dijkstra_excess_lambda);
    cfg.planner.epibtx.dijkstra_warehouse         = parse_bool_env         ("LORR_EPIBTX_DIJKSTRA_WAREHOUSE",      cfg.planner.epibtx.dijkstra_warehouse);
    cfg.planner.epibtx.dijkstra_city              = parse_bool_env         ("LORR_EPIBTX_DIJKSTRA_CITY",           cfg.planner.epibtx.dijkstra_city);
    cfg.planner.epibtx.dijkstra_city_lambda       = parse_nonneg_double_env("LORR_EPIBTX_DIJKSTRA_CITY_LAMBDA",    cfg.planner.epibtx.dijkstra_city_lambda);
    cfg.planner.epibtx.dijkstra_partition         = parse_bool_env         ("LORR_EPIBTX_DIJKSTRA_PARTITION",      cfg.planner.epibtx.dijkstra_partition);
    cfg.planner.epibtx.dijkstra_partition_size    = parse_positive_uint_env("LORR_EPIBTX_DIJKSTRA_PARTITION_SIZE", cfg.planner.epibtx.dijkstra_partition_size);
    cfg.planner.epibtx.dijkstra_threshold         = parse_nonneg_double_env("LORR_EPIBTX_DIJKSTRA_THRESHOLD",      cfg.planner.epibtx.dijkstra_threshold);
    cfg.planner.epibtx.dijkstra_penalty_cap       = parse_nonneg_uint_env  ("LORR_EPIBTX_DIJKSTRA_PENALTY_CAP",    cfg.planner.epibtx.dijkstra_penalty_cap);
    cfg.planner.epibtx.dijkstra_anticipatory_lambda      = parse_nonneg_double_env("LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA",      cfg.planner.epibtx.dijkstra_anticipatory_lambda);
    cfg.planner.epibtx.dijkstra_anticipatory_scale       = parse_nonneg_double_env("LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_SCALE",       cfg.planner.epibtx.dijkstra_anticipatory_scale);
    cfg.planner.epibtx.dijkstra_anticipatory_radius      = parse_nonneg_uint_env  ("LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_RADIUS",      cfg.planner.epibtx.dijkstra_anticipatory_radius);
    cfg.planner.epibtx.dijkstra_anticipatory_random_only = parse_bool_env         ("LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_RANDOM_ONLY", cfg.planner.epibtx.dijkstra_anticipatory_random_only);
    cfg.planner.epibtx.dijkstra_anticipatory_source      = parse_nonneg_uint_env  ("LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_SOURCE",      cfg.planner.epibtx.dijkstra_anticipatory_source);
    cfg.planner.epibtx.hm_congestion_lambda       = parse_nonneg_double_env("LORR_HM_CONGESTION_LAMBDA",      cfg.planner.epibtx.hm_congestion_lambda);
    cfg.planner.epibtx.hm_congestion_scale        = parse_nonneg_double_env("LORR_HM_CONGESTION_SCALE",       cfg.planner.epibtx.hm_congestion_scale);
    cfg.planner.epibtx.hm_congestion_cap          = parse_nonneg_uint_env  ("LORR_HM_CONGESTION_CAP",         cfg.planner.epibtx.hm_congestion_cap);
    cfg.planner.epibtx.hm_congestion_dump_every   = parse_positive_uint_env("LORR_HM_CONGESTION_DUMP_EVERY",  cfg.planner.epibtx.hm_congestion_dump_every);
    cfg.planner.epibtx.dyn_gg_usage_lambda        = parse_nonneg_double_env("LORR_EPIBTX_DYN_GG_USAGE_LAMBDA",        cfg.planner.epibtx.dyn_gg_usage_lambda);
    cfg.planner.epibtx.dyn_gg_contra_lambda       = parse_nonneg_double_env("LORR_EPIBTX_DYN_GG_CONTRA_LAMBDA",       cfg.planner.epibtx.dyn_gg_contra_lambda);
    cfg.planner.epibtx.dyn_gg_anticipatory_lambda = parse_nonneg_double_env("LORR_EPIBTX_DYN_GG_ANTICIPATORY_LAMBDA", cfg.planner.epibtx.dyn_gg_anticipatory_lambda);
    cfg.planner.epibtx.dyn_gg_scale               = parse_nonneg_double_env("LORR_EPIBTX_DYN_GG_SCALE",               cfg.planner.epibtx.dyn_gg_scale);
    cfg.planner.epibtx.dyn_gg_decay               = parse_nonneg_double_env("LORR_EPIBTX_DYN_GG_DECAY",               cfg.planner.epibtx.dyn_gg_decay);
    cfg.planner.epibtx.dyn_gg_cap                 = parse_nonneg_uint_env  ("LORR_EPIBTX_DYN_GG_CAP",                 cfg.planner.epibtx.dyn_gg_cap);
    cfg.planner.epibtx.dyn_gg_recompute_every     = parse_positive_uint_env("LORR_EPIBTX_DYN_GG_RECOMPUTE_EVERY",     cfg.planner.epibtx.dyn_gg_recompute_every);
    cfg.planner.epibtx.dyn_gg_random_only         = parse_bool_env         ("LORR_EPIBTX_DYN_GG_RANDOM_ONLY",         cfg.planner.epibtx.dyn_gg_random_only);
    cfg.planner.epibtx.dyn_gg_warehouse           = parse_bool_env         ("LORR_EPIBTX_DYN_GG_WAREHOUSE",           cfg.planner.epibtx.dyn_gg_warehouse);
    cfg.planner.epibtx.dijkstra_use_dyn_gg        = parse_bool_env         ("LORR_EPIBTX_DIJKSTRA_USE_DYN_GG",        cfg.planner.epibtx.dijkstra_use_dyn_gg);
    cfg.planner.epibtx.heat_priority_lambda       = parse_nonneg_double_env("LORR_EPIBTX_HEAT_PRIORITY_LAMBDA",       cfg.planner.epibtx.heat_priority_lambda);
    cfg.planner.epibtx.heat_priority_random_only  = parse_bool_env         ("LORR_EPIBTX_HEAT_PRIORITY_RANDOM_ONLY",  cfg.planner.epibtx.heat_priority_random_only);
    cfg.planner.epibtx.priority_field_decay       = parse_nonneg_double_env("LORR_EPIBTX_PRIORITY_FIELD_DECAY",       cfg.planner.epibtx.priority_field_decay);
    cfg.planner.epibtx.priority_field_boost_ema   = parse_bool_env         ("LORR_EPIBTX_PRIORITY_FIELD_BOOST_EMA",   cfg.planner.epibtx.priority_field_boost_ema);
    cfg.planner.epibtx.priority_field_turners_only = parse_bool_env        ("LORR_EPIBTX_PRIORITY_FIELD_TURNERS_ONLY", cfg.planner.epibtx.priority_field_turners_only);
    cfg.planner.epibtx.priority_base_next_wp      = parse_bool_env         ("LORR_EPIBTX_PRIORITY_BASE_NEXT_WP",      cfg.planner.epibtx.priority_base_next_wp);
    cfg.planner.pepibtx_lns2.st_construct         = parse_bool_env         ("LORR_PEPIBTX_ST_CONSTRUCT",           cfg.planner.pepibtx_lns2.st_construct);
    cfg.planner.epibtx.robot_power_exponent       = parse_positive_double_env("LORR_EPIBTX_ROBOT_POWER_EXPONENT",  cfg.planner.epibtx.robot_power_exponent);
    cfg.planner.epibtx.solve_passes               = parse_positive_uint_env("LORR_EPIBTX_SOLVE_PASSES",            cfg.planner.epibtx.solve_passes);
    cfg.planner.epibtx.single_pass                = parse_bool_env         ("LORR_EPIBTX_SINGLE_PASS",             cfg.planner.epibtx.single_pass);
    cfg.planner.epibtx.bargaining                 = parse_bool_env         ("LORR_EPIBTX_BARGAINING_MODE",         cfg.planner.epibtx.bargaining);
    cfg.planner.epibtx.gait_tiebreak              = parse_bool_env         ("LORR_EPIBTX_GAIT_TIEBREAK",           cfg.planner.epibtx.gait_tiebreak);
    cfg.planner.epibtx.drop_desired_tiebreak      = parse_bool_env         ("LORR_EPIBTX_DROP_DESIRED_TIEBREAK",   cfg.planner.epibtx.drop_desired_tiebreak);
    cfg.planner.epibtx.op_type_neutral            = parse_bool_env         ("LORR_EPIBTX_OP_TYPE_NEUTRAL",         cfg.planner.epibtx.op_type_neutral);
    cfg.planner.epibtx.leading_rotate_penalty     = parse_nonneg_double_env("LORR_EPIBTX_LEADING_ROTATE_PENALTY",  cfg.planner.epibtx.leading_rotate_penalty);
    cfg.planner.epibtx.preorient_penalty          = parse_nonneg_double_env("LORR_EPIBTX_PREORIENT_PENALTY",       cfg.planner.epibtx.preorient_penalty);
    cfg.planner.epibtx.momentum_bonus             = parse_nonneg_double_env("LORR_EPIBTX_MOMENTUM_BONUS",          cfg.planner.epibtx.momentum_bonus);
    cfg.planner.epibtx.terminal_facing_bonus      = parse_nonneg_double_env("LORR_EPIBTX_TERMINAL_FACING_BONUS",   cfg.planner.epibtx.terminal_facing_bonus);
    cfg.planner.epibtx.obj_profile_mode           = parse_nonneg_uint_env  ("LORR_EPIBTX_OBJ_PROFILE_MODE",        cfg.planner.epibtx.obj_profile_mode);
    cfg.planner.epibtx.obj_profile_beta           = parse_nonneg_uint_env  ("LORR_EPIBTX_OBJ_PROFILE_BETA",        cfg.planner.epibtx.obj_profile_beta);
    cfg.planner.epibtx.obj_profile_kappa          = parse_nonneg_uint_env  ("LORR_EPIBTX_OBJ_PROFILE_KAPPA",       cfg.planner.epibtx.obj_profile_kappa);
    cfg.planner.epibtx.op_inherit                 = parse_bool_env         ("LORR_EPIBTX_OP_INHERIT",              cfg.planner.epibtx.op_inherit);
    cfg.planner.epibtx.inherit_bonus              = parse_nonneg_double_env("LORR_EPIBTX_INHERIT_BONUS",            cfg.planner.epibtx.inherit_bonus);
    cfg.planner.epibtx.reservation_mode           = parse_nonneg_uint_env  ("LORR_EPIBTX_RESERVATION_MODE",        cfg.planner.epibtx.reservation_mode);
    cfg.planner.epibtx.ticktrue_release_lag       = parse_nonneg_uint_env  ("LORR_EPIBTX_TICKTRUE_RELEASE_LAG",    cfg.planner.epibtx.ticktrue_release_lag);
    cfg.planner.epibtx.ticktrue_tail_ac           = parse_nonneg_double_env("LORR_EPIBTX_TICKTRUE_TAIL_AC",        cfg.planner.epibtx.ticktrue_tail_ac);
    cfg.planner.epibtx.ticktrue_leadw_ticks       = parse_positive_uint_env("LORR_EPIBTX_TICKTRUE_LEADW_TICKS",    cfg.planner.epibtx.ticktrue_leadw_ticks);
    cfg.planner.epibtx.ticktrue_src_hold          = parse_bool_env         ("LORR_EPIBTX_TICKTRUE_SRC_HOLD",       cfg.planner.epibtx.ticktrue_src_hold);
    cfg.planner.epibtx.f_edge_mask                = parse_nonneg_uint_env  ("LORR_EPIBTX_F_EDGE_MASK",             cfg.planner.epibtx.f_edge_mask);
    cfg.planner.epibtx.f_edge_mask_junction       = parse_nonneg_uint_env  ("LORR_EPIBTX_F_EDGE_MASK_JUNCTION",    cfg.planner.epibtx.f_edge_mask_junction);
    cfg.planner.epibtx.f_edge_mask_dense          = parse_nonneg_uint_env  ("LORR_EPIBTX_F_EDGE_MASK_DENSE",       cfg.planner.epibtx.f_edge_mask_dense);
    cfg.planner.epibtx.freeze_committed_in_primitive = parse_bool_env      ("LORR_EPIBTX_FREEZE_COMMITTED",        cfg.planner.epibtx.freeze_committed_in_primitive);
    cfg.planner.epibtx.wait_retry_cap             = parse_nonneg_uint_env  ("LORR_EPIBTX_WAIT_RETRY",              cfg.planner.epibtx.wait_retry_cap);
    if (cfg.planner.epibtx.wait_retry_cap == 1u) {
        cfg.planner.epibtx.wait_retry_cap = static_cast<uint32_t>(std::numeric_limits<int>::max());
    }
    cfg.planner.epibtx.wait_retry_passes          = parse_positive_uint_env("LORR_EPIBTX_WAIT_RETRY_PASSES",       cfg.planner.epibtx.wait_retry_passes);
    cfg.planner.epibtx.wait_retry_push_mode       = parse_nonneg_uint_env  ("LORR_EPIBTX_WAIT_RETRY_PUSH",         cfg.planner.epibtx.wait_retry_push_mode);
    cfg.planner.epibtx.wait_retry_stuck_sort      = parse_bool_env         ("LORR_EPIBTX_WAIT_RETRY_STUCK_SORT",   cfg.planner.epibtx.wait_retry_stuck_sort);
    cfg.planner.epibtx.throttle_fraction          = parse_nonneg_double_env("LORR_EPIBTX_THROTTLE_FRACTION",       cfg.planner.epibtx.throttle_fraction);
    cfg.planner.epibtx.throttle_power_scale       = parse_nonneg_double_env("LORR_EPIBTX_THROTTLE_POWER_SCALE",    cfg.planner.epibtx.throttle_power_scale);
    cfg.planner.epibtx.throttle_retreat           = parse_bool_env         ("LORR_EPIBTX_THROTTLE_RETREAT",        cfg.planner.epibtx.throttle_retreat);
    cfg.planner.epibtx.block_penalty_lambda       = parse_nonneg_double_env("LORR_EPIBTX_BLOCK_PENALTY_LAMBDA",     cfg.planner.epibtx.block_penalty_lambda);
    cfg.planner.epibtx.block_penalty_min_my_pri   = parse_nonneg_uint_env  ("LORR_EPIBTX_BLOCK_PENALTY_MIN_MY_PRI", cfg.planner.epibtx.block_penalty_min_my_pri);
    cfg.planner.epibtx.block_penalty_mode         = parse_nonneg_uint_env  ("LORR_EPIBTX_BLOCK_PENALTY_MODE",       cfg.planner.epibtx.block_penalty_mode);
    cfg.planner.epibtx.hindrance_lambda           = parse_nonneg_double_env("LORR_EPIBTX_HINDRANCE_LAMBDA",         cfg.planner.epibtx.hindrance_lambda);
    cfg.planner.epibtx.hindrance_tiebreak         = parse_bool_env         ("LORR_EPIBTX_HINDRANCE_TIEBREAK",       cfg.planner.epibtx.hindrance_tiebreak);
    cfg.planner.epibtx.admission_lambda           = parse_nonneg_double_env("LORR_EPIBTX_ADMISSION_LAMBDA",         cfg.planner.epibtx.admission_lambda);
    cfg.planner.epibtx.admission_thr              = parse_nonneg_uint_env  ("LORR_EPIBTX_ADMISSION_THR",            cfg.planner.epibtx.admission_thr);
    cfg.planner.epibtx.admission_window           = parse_nonneg_uint_env  ("LORR_EPIBTX_ADMISSION_WINDOW",         cfg.planner.epibtx.admission_window);
    cfg.planner.epibtx.admission_stuck_thr        = parse_nonneg_double_env("LORR_EPIBTX_ADMISSION_STUCK_THR",      cfg.planner.epibtx.admission_stuck_thr);
    cfg.planner.epibtx.obj_path_progress_lambda      = parse_nonneg_double_env("LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA",      cfg.planner.epibtx.obj_path_progress_lambda);
    cfg.planner.epibtx.obj_path_progress_random_only = parse_bool_env         ("LORR_EPIBTX_OBJ_PATH_PROGRESS_RANDOM_ONLY", cfg.planner.epibtx.obj_path_progress_random_only);
    cfg.planner.epibtx.obj_follow_lambda             = parse_nonneg_double_env("LORR_EPIBTX_OBJ_FOLLOW_LAMBDA",             cfg.planner.epibtx.obj_follow_lambda);
    cfg.planner.epibtx.obj_follow_samedir            = parse_bool_env         ("LORR_EPIBTX_OBJ_FOLLOW_SAMEDIR",            cfg.planner.epibtx.obj_follow_samedir);
    cfg.planner.epibtx.obj_follow_room_only          = parse_bool_env         ("LORR_EPIBTX_OBJ_FOLLOW_ROOM_ONLY",         cfg.planner.epibtx.obj_follow_room_only);
    cfg.planner.epibtx.obj_arrive_bonus              = parse_nonneg_double_env("LORR_EPIBTX_OBJ_ARRIVE_BONUS",              cfg.planner.epibtx.obj_arrive_bonus);
    cfg.planner.epibtx.obj_uniform_power             = parse_bool_env         ("LORR_EPIBTX_OBJ_UNIFORM_POWER",             cfg.planner.epibtx.obj_uniform_power);
    cfg.planner.epibtx.obj_uniform_power_random_only = parse_bool_env         ("LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY", cfg.planner.epibtx.obj_uniform_power_random_only);
    cfg.planner.epibtx.obj_power_floor               = parse_nonneg_double_env("LORR_EPIBTX_OBJ_POWER_FLOOR",               cfg.planner.epibtx.obj_power_floor);
    cfg.planner.epibtx.lns_anneal_tol                = parse_nonneg_double_env("LORR_EPIBTX_LNS_ANNEAL_TOL_CFG",            cfg.planner.epibtx.lns_anneal_tol);
    cfg.planner.epibtx.lns_anneal_tol_random_only    = parse_bool_env         ("LORR_EPIBTX_LNS_ANNEAL_TOL_RANDOM_ONLY",   cfg.planner.epibtx.lns_anneal_tol_random_only);
    cfg.planner.epibtx.obj_stuck_flatten_thr         = parse_nonneg_uint_env  ("LORR_EPIBTX_OBJ_STUCK_FLATTEN_THR",         cfg.planner.epibtx.obj_stuck_flatten_thr);
    cfg.planner.epibtx.obj_stuck_flatten_random_only = parse_bool_env         ("LORR_EPIBTX_OBJ_STUCK_FLATTEN_RANDOM_ONLY", cfg.planner.epibtx.obj_stuck_flatten_random_only);
    cfg.planner.epibtx.osc_boost_thr                 = parse_nonneg_uint_env  ("LORR_EPIBTX_OSC_BOOST_THR",                 cfg.planner.epibtx.osc_boost_thr);
    cfg.planner.epibtx.osc_boost_power               = parse_double_env       ("LORR_EPIBTX_OSC_BOOST_POWER",               cfg.planner.epibtx.osc_boost_power);
    cfg.planner.epibtx.neargoal_deprio_dist          = parse_nonneg_uint_env  ("LORR_EPIBTX_NEARGOAL_DEPRIO_DIST",          cfg.planner.epibtx.neargoal_deprio_dist);
    cfg.planner.epibtx.neargoal_deprio_factor        = parse_nonneg_double_env("LORR_EPIBTX_NEARGOAL_DEPRIO_FACTOR",        cfg.planner.epibtx.neargoal_deprio_factor);
    cfg.planner.epibtx.awm_gamma                     = parse_double_env       ("LORR_EPIBTX_AWM_GAMMA",                     cfg.planner.epibtx.awm_gamma);
    cfg.planner.epibtx.awm_alpha                     = parse_nonneg_double_env("LORR_EPIBTX_AWM_ALPHA",                     cfg.planner.epibtx.awm_alpha);
    cfg.planner.epibtx.awm_base                      = parse_positive_double_env("LORR_EPIBTX_AWM_BASE",                    cfg.planner.epibtx.awm_base);
    cfg.planner.epibtx.awm_cap_lo                    = parse_nonneg_double_env("LORR_EPIBTX_AWM_CAP_LO",                    cfg.planner.epibtx.awm_cap_lo);
    cfg.planner.epibtx.awm_cap_hi                    = parse_nonneg_double_env("LORR_EPIBTX_AWM_CAP_HI",                    cfg.planner.epibtx.awm_cap_hi);
    cfg.planner.epibtx.ap_delay_lambda               = parse_double_env       ("LORR_EPIBTX_AP_DELAY_LAMBDA",               cfg.planner.epibtx.ap_delay_lambda);
    cfg.planner.epibtx.ap_delay_scale                = parse_positive_double_env("LORR_EPIBTX_AP_DELAY_SCALE",              cfg.planner.epibtx.ap_delay_scale);
    cfg.planner.epibtx.ap_let_lambda                 = parse_double_env       ("LORR_EPIBTX_AP_LET_LAMBDA",                 cfg.planner.epibtx.ap_let_lambda);
    cfg.planner.epibtx.ap_let_scale                  = parse_positive_double_env("LORR_EPIBTX_AP_LET_SCALE",                cfg.planner.epibtx.ap_let_scale);
    cfg.planner.epibtx.ap_stuck_lambda               = parse_double_env       ("LORR_EPIBTX_AP_STUCK_LAMBDA",               cfg.planner.epibtx.ap_stuck_lambda);
    cfg.planner.epibtx.ap_stuck_scale                = parse_positive_double_env("LORR_EPIBTX_AP_STUCK_SCALE",              cfg.planner.epibtx.ap_stuck_scale);
    cfg.planner.epibtx.agent_priority_enable         = parse_bool_env          ("LORR_EPIBTX_AGENT_PRIORITY_ENABLE",         cfg.planner.epibtx.agent_priority_enable);
    cfg.planner.epibtx.agent_priority_dist_lambda    = parse_nonneg_double_env ("LORR_EPIBTX_AGENT_PRIORITY_DIST_LAMBDA",    cfg.planner.epibtx.agent_priority_dist_lambda);
    cfg.planner.epibtx.agent_priority_near_high      = parse_bool_env          ("LORR_EPIBTX_AGENT_PRIORITY_NEAR_HIGH",      cfg.planner.epibtx.agent_priority_near_high);
    cfg.planner.epibtx.agent_priority_full_task      = parse_bool_env          ("LORR_EPIBTX_AGENT_PRIORITY_FULL_TASK",      cfg.planner.epibtx.agent_priority_full_task);
    cfg.planner.epibtx.agent_priority_stuck_lambda   = parse_nonneg_double_env ("LORR_EPIBTX_AGENT_PRIORITY_STUCK_LAMBDA",   cfg.planner.epibtx.agent_priority_stuck_lambda);
    cfg.planner.epibtx.agent_priority_stuck_thr      = parse_nonneg_uint_env   ("LORR_EPIBTX_AGENT_PRIORITY_STUCK_THR",      cfg.planner.epibtx.agent_priority_stuck_thr);
    cfg.planner.epibtx.agent_priority_stuck_scale    = parse_positive_double_env("LORR_EPIBTX_AGENT_PRIORITY_STUCK_SCALE",   cfg.planner.epibtx.agent_priority_stuck_scale);
    cfg.planner.epibtx.order_stuck_lambda            = parse_nonneg_double_env ("LORR_EPIBTX_ORDER_STUCK_LAMBDA",            cfg.planner.epibtx.order_stuck_lambda);
    cfg.planner.epibtx.order_stuck_thr               = parse_nonneg_uint_env   ("LORR_EPIBTX_ORDER_STUCK_THR",               cfg.planner.epibtx.order_stuck_thr);
    cfg.planner.epibtx.order_stuck_scale             = parse_positive_double_env("LORR_EPIBTX_ORDER_STUCK_SCALE",            cfg.planner.epibtx.order_stuck_scale);
    cfg.planner.epibtx.order_field_lambda            = parse_nonneg_double_env ("LORR_EPIBTX_ORDER_FIELD_LAMBDA",            cfg.planner.epibtx.order_field_lambda);
    cfg.planner.epibtx.objective_power_mode          = parse_nonneg_uint_env   ("LORR_EPIBTX_OBJECTIVE_POWER_MODE",          cfg.planner.epibtx.objective_power_mode);
    cfg.planner.epibtx.objective_power_floor         = parse_nonneg_double_env ("LORR_EPIBTX_OBJECTIVE_POWER_FLOOR",         cfg.planner.epibtx.objective_power_floor);
    cfg.planner.epibtx.mobj_follow_lambda            = parse_nonneg_double_env ("LORR_EPIBTX_MOBJ_FOLLOW_LAMBDA",            cfg.planner.epibtx.mobj_follow_lambda);
    cfg.planner.epibtx.mobj_headon_lambda            = parse_nonneg_double_env ("LORR_EPIBTX_MOBJ_HEADON_LAMBDA",            cfg.planner.epibtx.mobj_headon_lambda);
    cfg.planner.epibtx.mobj_congestion_lambda        = parse_nonneg_double_env ("LORR_EPIBTX_MOBJ_CONGESTION_LAMBDA",        cfg.planner.epibtx.mobj_congestion_lambda);
    cfg.planner.epibtx.mobj_yield_lambda             = parse_nonneg_double_env ("LORR_EPIBTX_MOBJ_YIELD_LAMBDA",             cfg.planner.epibtx.mobj_yield_lambda);
    cfg.planner.epibtx.mobj_arrive_lambda            = parse_nonneg_double_env ("LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA",            cfg.planner.epibtx.mobj_arrive_lambda);
    // SCORE_GATE: WAREHOUSE-флаг (→2) приоритетнее общего (→1); ни один → 0.
    if (parse_bool_env("LORR_EPIBTX_SCORE_GATE_WAREHOUSE", false)) {
        cfg.planner.epibtx.score_gate_mode = 2u;
    } else if (parse_bool_env("LORR_EPIBTX_SCORE_GATE", false)) {
        cfg.planner.epibtx.score_gate_mode = 1u;
    }
    cfg.planner.epibtx.chain_dead_end_mode        = parse_nonneg_uint_env  ("LORR_EPIBTX_CHAIN_DEAD_END",          cfg.planner.epibtx.chain_dead_end_mode);
    cfg.planner.epibtx.chain_depth_limit          = parse_nonneg_uint_env  ("LORR_EPIBTX_CHAIN_DEPTH_LIMIT",       cfg.planner.epibtx.chain_depth_limit);
    cfg.planner.epibtx.stuck_push_thr             = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_PUSH_THR",          cfg.planner.epibtx.stuck_push_thr);
    cfg.planner.epibtx.stuck_tiebreak             = parse_bool_env         ("LORR_EPIBTX_STUCK_TIEBREAK",          cfg.planner.epibtx.stuck_tiebreak);
    cfg.planner.epibtx.stuck_tiebreak_thr         = parse_nonneg_uint_env  ("LORR_EPIBTX_STUCK_TIEBREAK_THR",      cfg.planner.epibtx.stuck_tiebreak_thr);
    cfg.planner.epibtx.force_rotate_per_agent_thr = parse_nonneg_uint_env  ("LORR_EPIBTX_FORCE_ROTATE_PER_AGENT_THR", cfg.planner.epibtx.force_rotate_per_agent_thr);
    cfg.planner.epibtx.force_rotate_tight_only    = parse_bool_env         ("LORR_EPIBTX_FORCE_ROTATE_TIGHT_ONLY", cfg.planner.epibtx.force_rotate_tight_only);
    cfg.planner.epibtx.prepass_topk               = parse_nonneg_uint_env  ("LORR_EPIBTX_HIGH_PRI_PREPASS_TOPK",   cfg.planner.epibtx.prepass_topk);
    // NPHASE (если задан непустым) приоритетнее TWO_PHASE-флага (→ n_phases=1).
    {
        const char *nphase_raw = std::getenv("LORR_EPIBTX_NPHASE");
        if (nphase_raw != nullptr && nphase_raw[0] != '\0') {
            cfg.planner.epibtx.n_phases = parse_nonneg_uint_env("LORR_EPIBTX_NPHASE", cfg.planner.epibtx.n_phases);
        } else if (parse_bool_env("LORR_EPIBTX_TWO_PHASE", false)) {
            cfg.planner.epibtx.n_phases = 1u;
        }
    }
    cfg.planner.epibtx.phase0_reverse             = parse_bool_env         ("LORR_EPIBTX_TWO_PHASE_REVERSE",       cfg.planner.epibtx.phase0_reverse);
    cfg.planner.epibtx.w_reasons_enabled          = parse_bool_env         ("LORR_EPIBTX_W_REASONS",               cfg.planner.epibtx.w_reasons_enabled);
    cfg.planner.epibtx.w_reasons_tick_from        = parse_nonneg_uint_env  ("LORR_EPIBTX_W_REASONS_TICK_FROM",     cfg.planner.epibtx.w_reasons_tick_from);
    cfg.planner.epibtx.w_reasons_tick_to          = parse_nonneg_uint_env  ("LORR_EPIBTX_W_REASONS_TICK_TO",       cfg.planner.epibtx.w_reasons_tick_to);
    cfg.planner.epibtx.w_reasons_max              = parse_nonneg_uint_env  ("LORR_EPIBTX_W_REASONS_MAX",           cfg.planner.epibtx.w_reasons_max);
    cfg.planner.epibtx.trace_enabled              = parse_bool_env         ("LORR_EPIBTX_TRACE",                   cfg.planner.epibtx.trace_enabled);
    cfg.planner.epibtx.trace_tick_from            = parse_nonneg_uint_env  ("LORR_EPIBTX_TRACE_TICK_FROM",         cfg.planner.epibtx.trace_tick_from);
    cfg.planner.epibtx.trace_tick_to              = parse_nonneg_uint_env  ("LORR_EPIBTX_TRACE_TICK_TO",           cfg.planner.epibtx.trace_tick_to);
    cfg.planner.epibtx.diag_stats                 = parse_bool_env         ("LORR_EPIBTX_DIAG_STATS",              cfg.planner.epibtx.diag_stats);
    cfg.planner.epibtx.opsel_stats                = parse_bool_env         ("LORR_STRAPLE_OP_SELECT_STATS",        cfg.planner.epibtx.opsel_stats);
    cfg.planner.epibtx.inherit_log                = parse_bool_env         ("LORR_EPIBTX_INHERIT_LOG",             cfg.planner.epibtx.inherit_log);
    cfg.planner.epibtx.collide_from_depth         = parse_nonneg_uint_env  ("LORR_EPIBTX2_COLLIDE_FROM_DEPTH",     cfg.planner.epibtx.collide_from_depth);
    cfg.planner.epibtx.collide_penalty            = parse_nonneg_double_env("LORR_EPIBTX2_COLLIDE_PENALTY",        cfg.planner.epibtx.collide_penalty);
    cfg.planner.epibtx.collide_edges              = parse_bool_env         ("LORR_EPIBTX2_COLLIDE_EDGES",          cfg.planner.epibtx.collide_edges);
    cfg.planner.epibtx.collide_emit_safe          = parse_bool_env         ("LORR_EPIBTX2_COLLIDE_EMIT_SAFE",      cfg.planner.epibtx.collide_emit_safe);
    cfg.planner.epibtx.collide_prefer_free        = parse_bool_env         ("LORR_EPIBTX2_COLLIDE_PREFER_FREE",    cfg.planner.epibtx.collide_prefer_free);
    cfg.planner.epibtx.collide_vertices           = parse_bool_env         ("LORR_EPIBTX2_COLLIDE_VERTICES",       cfg.planner.epibtx.collide_vertices);
    cfg.planner.epibtx.collide_wait_strict        = parse_bool_env         ("LORR_EPIBTX2_COLLIDE_WAIT_STRICT",    cfg.planner.epibtx.collide_wait_strict);
    cfg.planner.epibtx.collide_score_gate         = parse_bool_env         ("LORR_EPIBTX2_COLLIDE_SCORE_GATE",     cfg.planner.epibtx.collide_score_gate);
    cfg.planner.epibtx.collide_stuck_thr          = parse_positive_uint_env("LORR_EPIBTX2_COLLIDE_STUCK_THR",      cfg.planner.epibtx.collide_stuck_thr);
    cfg.scheduler.greedy.source_weight            = parse_positive_uint_env("LORR_GREEDY_SOURCE_WEIGHT",         cfg.scheduler.greedy.source_weight);
    cfg.scheduler.multi_greedy.queue_depth        = parse_positive_uint_env("LORR_MULTI_GREEDY_QUEUE_DEPTH",     cfg.scheduler.multi_greedy.queue_depth);
    cfg.scheduler.multi_greedy.source_weight      = parse_positive_uint_env("LORR_MULTI_GREEDY_SOURCE_WEIGHT",   cfg.scheduler.multi_greedy.source_weight);
    cfg.scheduler.hungarian_greedy.source_weight      = parse_positive_uint_env("LORR_HUNGARIAN_GREEDY_SOURCE_WEIGHT",  cfg.scheduler.hungarian_greedy.source_weight);
    cfg.scheduler.hungarian_greedy.threshold          = parse_positive_uint_env("LORR_HUNGARIAN_GREEDY_THRESHOLD",      cfg.scheduler.hungarian_greedy.threshold);
    cfg.scheduler.hungarian_greedy.stability_bonus    = parse_nonneg_uint_env  ("LORR_HUNGARIAN_GREEDY_STABILITY_BONUS",cfg.scheduler.hungarian_greedy.stability_bonus);
    cfg.scheduler.topk_hungarian_greedy.source_weight = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT",    cfg.scheduler.topk_hungarian_greedy.source_weight);
    cfg.scheduler.topk_hungarian_greedy.threshold     = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_THRESHOLD",        cfg.scheduler.topk_hungarian_greedy.threshold);
    cfg.scheduler.topk_hungarian_greedy.k             = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_K",                cfg.scheduler.topk_hungarian_greedy.k);
    cfg.scheduler.topk_hungarian_greedy.lookahead_k   = parse_nonneg_uint_env  ("LORR_TOPK_HUNGARIAN_LOOKAHEAD_K",      cfg.scheduler.topk_hungarian_greedy.lookahead_k);
    cfg.scheduler.topk_hungarian_greedy.lookahead_pct = parse_nonneg_uint_env  ("LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT",    cfg.scheduler.topk_hungarian_greedy.lookahead_pct);
    cfg.scheduler.topk_hungarian_greedy.lookahead_base = parse_nonneg_uint_env ("LORR_TOPK_HUNGARIAN_LOOKAHEAD_BASE",   cfg.scheduler.topk_hungarian_greedy.lookahead_base);
    cfg.scheduler.topk_hungarian_greedy.lookahead_queue_depth = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_QUEUE_DEPTH", cfg.scheduler.topk_hungarian_greedy.lookahead_queue_depth);
    cfg.scheduler.topk_hungarian_greedy.lookahead_offset_weight = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_LOOKAHEAD_OFFSET_WEIGHT", cfg.scheduler.topk_hungarian_greedy.lookahead_offset_weight);
    cfg.scheduler.topk_hungarian_greedy.stability_bonus = parse_nonneg_uint_env("LORR_TOPK_HUNGARIAN_STABILITY_BONUS",  cfg.scheduler.topk_hungarian_greedy.stability_bonus);
    cfg.scheduler.topk_hungarian_greedy.dhm_lambda          = parse_nonneg_double_env("LORR_TOPK_HUNGARIAN_DHM_LAMBDA",          cfg.scheduler.topk_hungarian_greedy.dhm_lambda);
    cfg.scheduler.topk_hungarian_greedy.dhm_scale           = parse_nonneg_double_env("LORR_TOPK_HUNGARIAN_DHM_SCALE",           cfg.scheduler.topk_hungarian_greedy.dhm_scale);
    cfg.scheduler.topk_hungarian_greedy.dhm_recompute_every = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_DHM_RECOMPUTE_EVERY", cfg.scheduler.topk_hungarian_greedy.dhm_recompute_every);
    cfg.scheduler.topk_hungarian_greedy.dhm_max_targets     = parse_nonneg_uint_env  ("LORR_TOPK_HUNGARIAN_DHM_MAX_TARGETS",     cfg.scheduler.topk_hungarian_greedy.dhm_max_targets);
    cfg.scheduler.topk_hungarian_greedy.dhm_budget_ms       = parse_nonneg_uint_env  ("LORR_TOPK_HUNGARIAN_DHM_BUDGET_MS",       cfg.scheduler.topk_hungarian_greedy.dhm_budget_ms);
    cfg.scheduler.topk_hungarian_greedy.dhm_random_only     = parse_bool_env         ("LORR_TOPK_HUNGARIAN_DHM_RANDOM_ONLY",     cfg.scheduler.topk_hungarian_greedy.dhm_random_only);
    cfg.scheduler.topk_hungarian_greedy.refine_iters        = parse_nonneg_uint_env  ("LORR_TOPK_HUNGARIAN_REFINE_ITERS",        cfg.scheduler.topk_hungarian_greedy.refine_iters);
    cfg.scheduler.topk_hungarian_greedy.refine_k            = parse_nonneg_uint_env  ("LORR_TOPK_HUNGARIAN_REFINE_K",            cfg.scheduler.topk_hungarian_greedy.refine_k);
    cfg.scheduler.topk_hungarian_greedy.greedy_regret_order = parse_nonneg_uint_env  ("LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER", cfg.scheduler.topk_hungarian_greedy.greedy_regret_order);
    cfg.scheduler.topk_hungarian_greedy.task_metric_min_dirs = parse_nonneg_uint_env ("LORR_TOPK_HUNGARIAN_TASK_METRIC_MIN_DIRS", cfg.scheduler.topk_hungarian_greedy.task_metric_min_dirs);
    cfg.scheduler.topk_hungarian_greedy.task_metric_weight   = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_TASK_METRIC_WEIGHT",  cfg.scheduler.topk_hungarian_greedy.task_metric_weight);
    cfg.scheduler.topk_hungarian_greedy.sched_cong_weight    = parse_nonneg_double_env("LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT",   cfg.scheduler.topk_hungarian_greedy.sched_cong_weight);
    cfg.scheduler.topk_hungarian_greedy.sched_cong_zone      = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_SCHED_CONG_ZONE",     cfg.scheduler.topk_hungarian_greedy.sched_cong_zone);
    cfg.scheduler.topk_hungarian_greedy.greedy_zone_weight   = parse_nonneg_double_env("LORR_TOPK_HUNGARIAN_GREEDY_ZONE_WEIGHT",  cfg.scheduler.topk_hungarian_greedy.greedy_zone_weight);
    cfg.scheduler.topk_hungarian_greedy.greedy_zone_size     = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_GREEDY_ZONE_SIZE",    cfg.scheduler.topk_hungarian_greedy.greedy_zone_size);
    cfg.scheduler.topk_hungarian_greedy.greedy_zone_step_cap = parse_positive_uint_env("LORR_TOPK_HUNGARIAN_GREEDY_ZONE_STEP_CAP",cfg.scheduler.topk_hungarian_greedy.greedy_zone_step_cap);
    cfg.scheduler.enable_reassign                     = parse_bool_env          ("LORR_SCHEDULER_REASSIGN",             cfg.scheduler.enable_reassign);
    cfg.scheduler.oneshot                             = parse_bool_env          ("LORR_SCHEDULER_ONESHOT",              cfg.scheduler.oneshot);
    cfg.scheduler.bg_reassign_guard                   = parse_nonneg_uint_env    ("LORR_SCHEDULER_BG_REASSIGN_GUARD",    cfg.scheduler.bg_reassign_guard);
    cfg.scheduler.bg_reassign_guard_random            = parse_nonneg_uint_env    ("LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM", cfg.scheduler.bg_reassign_guard_random);
    cfg.scheduler.reassign_cap                        = parse_nonneg_uint_env    ("LORR_SCHEDULER_REASSIGN_CAP",         cfg.scheduler.reassign_cap);
    cfg.scheduler.reassign_min_hold_ticks             = parse_nonneg_uint_env    ("LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS", cfg.scheduler.reassign_min_hold_ticks);
    cfg.scheduler.reassign_switch_margin_pct          = parse_nonneg_uint_env    ("LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT", cfg.scheduler.reassign_switch_margin_pct);
    cfg.scheduler.reassign_switch_margin_pct_warehouse = parse_nonneg_uint_env   ("LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT_WAREHOUSE", cfg.scheduler.reassign_switch_margin_pct_warehouse);
    cfg.scheduler.reassign_pingpong_guard             = parse_bool_env           ("LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD", cfg.scheduler.reassign_pingpong_guard);
    cfg.scheduler.reassign_max_switches_per_window    = parse_nonneg_uint_env    ("LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW", cfg.scheduler.reassign_max_switches_per_window);
    cfg.scheduler.reassign_switch_window_ticks        = parse_positive_uint_env  ("LORR_SCHEDULER_REASSIGN_SWITCH_WINDOW_TICKS", cfg.scheduler.reassign_switch_window_ticks);
    cfg.scheduler.background_time_limit_ms            = static_cast<int>(parse_nonneg_uint_env("LORR_SCHEDULER_BACKGROUND_TL_MS", static_cast<uint32_t>(cfg.scheduler.background_time_limit_ms)));
    cfg.scheduler.step_stretch                        = parse_bool_env          ("LORR_SCHEDULER_STEP_STRETCH",         cfg.scheduler.step_stretch);
    cfg.scheduler.continuous                          = parse_bool_env          ("LORR_SCHEDULER_CONTINUOUS",           cfg.scheduler.continuous);
    cfg.scheduler.continuous_releases                 = parse_bool_env          ("LORR_SCHEDULER_CONTINUOUS_RELEASES",  cfg.scheduler.continuous_releases);
    cfg.scheduler.continuous_hard_commit              = parse_bool_env          ("LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT", cfg.scheduler.continuous_hard_commit);
    cfg.planner.fresh_goals                           = parse_bool_env          ("LORR_PLANNER_FRESH_GOALS",            cfg.planner.fresh_goals);
    cfg.scheduler.scheduler_wait_ms                   = static_cast<int>(parse_nonneg_uint_env("LORR_SCHEDULER_WAIT_MS",       static_cast<uint32_t>(cfg.scheduler.scheduler_wait_ms)));
    cfg.scheduler.bg_fresh_wait_ms                    = static_cast<int>(parse_nonneg_uint_env("LORR_SCHEDULER_BG_FRESH_WAIT_MS", static_cast<uint32_t>(cfg.scheduler.bg_fresh_wait_ms)));
    cfg.scheduler.persist_dp_rebuild_budget_ms        = parse_nonneg_uint_env    ("LORR_SCHEDULER_PERSIST_DP_REBUILD_BUDGET_MS", cfg.scheduler.persist_dp_rebuild_budget_ms);
    cfg.scheduler.active_fraction                     = parse_nonneg_double_env  ("LORR_SCHEDULER_ACTIVE_FRACTION",      cfg.scheduler.active_fraction);
    cfg.scheduler.active_nearest_fraction             = parse_nonneg_double_env  ("LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION", cfg.scheduler.active_nearest_fraction);
    cfg.scheduler.throttle_stuck_zone                 = parse_nonneg_uint_env    ("LORR_SCHEDULER_THROTTLE_STUCK_ZONE",  cfg.scheduler.throttle_stuck_zone);
    cfg.scheduler.throttle_stuck_ticks                = parse_positive_uint_env  ("LORR_SCHEDULER_THROTTLE_STUCK_TICKS", cfg.scheduler.throttle_stuck_ticks);
    cfg.scheduler.throttle_stuck_min                  = parse_positive_uint_env  ("LORR_SCHEDULER_THROTTLE_STUCK_MIN",   cfg.scheduler.throttle_stuck_min);
    cfg.scheduler.throttle_stuck_park_owners          = parse_bool_env           ("LORR_SCHEDULER_THROTTLE_STUCK_PARK_OWNERS", cfg.scheduler.throttle_stuck_park_owners);
    cfg.scheduler.spread_active_zone                  = parse_nonneg_uint_env    ("LORR_SCHEDULER_SPREAD_ACTIVE_ZONE",   cfg.scheduler.spread_active_zone);
    cfg.scheduler.spread_key                          = parse_nonneg_uint_env    ("LORR_SCHEDULER_SPREAD_KEY",           cfg.scheduler.spread_key);
    cfg.scheduler.spread_capacity                     = parse_nonneg_uint_env    ("LORR_SCHEDULER_SPREAD_CAPACITY",      cfg.scheduler.spread_capacity);
    cfg.scheduler.corridor_cap                        = parse_nonneg_uint_env    ("LORR_SCHEDULER_CORRIDOR_CAP",         cfg.scheduler.corridor_cap);
    cfg.scheduler.component_lambda                    = parse_nonneg_double_env  ("LORR_SCHEDULER_COMPONENT_LAMBDA",     cfg.scheduler.component_lambda);
    cfg.scheduler.component_headon_lambda             = parse_nonneg_double_env  ("LORR_SCHEDULER_COMPONENT_HEADON_LAMBDA", cfg.scheduler.component_headon_lambda);
    cfg.scheduler.component_time_hops                 = parse_nonneg_uint_env    ("LORR_SCHEDULER_COMPONENT_TIME_HOPS",  cfg.scheduler.component_time_hops);
    cfg.scheduler.component_weighted_paths            = parse_bool_env           ("LORR_SCHEDULER_COMPONENT_WEIGHTED_PATHS", cfg.scheduler.component_weighted_paths);
    cfg.scheduler.strack_profile                      = parse_bool_env          ("LORR_SCHEDULER_STRACK_PROFILE",       cfg.scheduler.strack_profile);
    cfg.scheduler.ssp_greedy.source_weight            = parse_positive_uint_env("LORR_SSP_GREEDY_SOURCE_WEIGHT",        cfg.scheduler.ssp_greedy.source_weight);
    cfg.scheduler.ssp_greedy.threshold                = parse_positive_uint_env("LORR_SSP_GREEDY_THRESHOLD",            cfg.scheduler.ssp_greedy.threshold);
    cfg.scheduler.ssp_greedy.k                        = parse_positive_uint_env("LORR_SSP_GREEDY_K",                    cfg.scheduler.ssp_greedy.k);
    cfg.scheduler.lns.source_weight                   = parse_positive_uint_env("LORR_LNS_SOURCE_WEIGHT",               cfg.scheduler.lns.source_weight);
    cfg.scheduler.lns.max_iters                       = parse_positive_uint_env("LORR_LNS_MAX_ITERS",                   cfg.scheduler.lns.max_iters);
    cfg.scheduler.lns.swap_fraction                   = parse_nonneg_uint_env  ("LORR_LNS_SWAP_FRACTION",               cfg.scheduler.lns.swap_fraction);
    cfg.scheduler.lns.initial_solver                  = parse_nonneg_uint_env  ("LORR_LNS_INITIAL_SOLVER",              cfg.scheduler.lns.initial_solver);
    cfg.scheduler.lns.initial_hungarian_threshold     = parse_positive_uint_env("LORR_LNS_INITIAL_HUNGARIAN_THRESHOLD", cfg.scheduler.lns.initial_hungarian_threshold);
    cfg.scheduler.lns.objective_kind                  = parse_nonneg_uint_env  ("LORR_LNS_OBJECTIVE",                   cfg.scheduler.lns.objective_kind);
    cfg.scheduler.lns.destroy_max_iters               = parse_nonneg_uint_env  ("LORR_LNS_DESTROY_MAX_ITERS",           cfg.scheduler.lns.destroy_max_iters);
    cfg.scheduler.lns.full_budget                     = parse_bool_env          ("LORR_LNS_FULL_BUDGET",                 cfg.scheduler.lns.full_budget);
    cfg.scheduler.lns.congestion_weight               = parse_nonneg_double_env ("LORR_LNS_CONGESTION_WEIGHT",           cfg.scheduler.lns.congestion_weight);
    cfg.scheduler.lns.congestion_block                = parse_positive_uint_env ("LORR_LNS_CONGESTION_BLOCK",            cfg.scheduler.lns.congestion_block);
    cfg.scheduler.lns.force_sequential                = parse_bool_env          ("LORR_LNS_FORCE_SEQUENTIAL",            cfg.scheduler.lns.force_sequential);
    cfg.scheduler.lns2.source_weight                  = parse_positive_uint_env("LORR_LNS2_SOURCE_WEIGHT",              cfg.scheduler.lns2.source_weight);
    cfg.scheduler.lns2.max_iters                      = parse_positive_uint_env("LORR_LNS2_MAX_ITERS",                  cfg.scheduler.lns2.max_iters);
    cfg.scheduler.lns2.swap_fraction                  = parse_nonneg_uint_env  ("LORR_LNS2_SWAP_FRACTION",              cfg.scheduler.lns2.swap_fraction);
    cfg.scheduler.lns2.initial_solver                 = parse_nonneg_uint_env  ("LORR_LNS2_INITIAL_SOLVER",             cfg.scheduler.lns2.initial_solver);
    cfg.scheduler.lns2.initial_hungarian_threshold    = parse_positive_uint_env("LORR_LNS2_INITIAL_HUNGARIAN_THRESHOLD",cfg.scheduler.lns2.initial_hungarian_threshold);
    cfg.scheduler.lns2.objective_kind                 = parse_nonneg_uint_env  ("LORR_LNS2_OBJECTIVE",                  cfg.scheduler.lns2.objective_kind);
    cfg.scheduler.lns2.mode                           = parse_nonneg_uint_env  ("LORR_LNS2_MODE",                       cfg.scheduler.lns2.mode);
    cfg.scheduler.lns2.destroy_max_iters              = parse_nonneg_uint_env  ("LORR_LNS2_DESTROY_MAX_ITERS",          cfg.scheduler.lns2.destroy_max_iters);
    // PRIORITY_TPG executor knobs
    cfg.executor.priority_tpg.dist_weight     = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_DIST_WEIGHT",   static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.dist_weight))));
    cfg.executor.priority_tpg.staged_weight   = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_STAGED_WEIGHT", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.staged_weight))));
    cfg.executor.priority_tpg.age_weight      = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_AGE_WEIGHT",    static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.age_weight))));
    cfg.executor.priority_tpg.delay_weight    = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_DELAY_WEIGHT",  static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.delay_weight))));
    cfg.executor.priority_tpg.enable_swap_check = parse_bool_env("LORR_PRIORITY_TPG_SWAP_CHECK", cfg.executor.priority_tpg.enable_swap_check);
    cfg.executor.priority_tpg.max_passes      = static_cast<int32_t>(parse_positive_uint_env("LORR_PRIORITY_TPG_MAX_PASSES",  static_cast<uint32_t>(std::max(1, cfg.executor.priority_tpg.max_passes))));
    cfg.executor.priority_tpg.use_hm_distance = parse_bool_env("LORR_PRIORITY_TPG_USE_HM", cfg.executor.priority_tpg.use_hm_distance);
    cfg.executor.priority_tpg.chain_bonus     = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_CHAIN_BONUS", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.chain_bonus))));
    cfg.executor.priority_tpg.random_tie_break = parse_bool_env("LORR_PRIORITY_TPG_RANDOM_TIE", cfg.executor.priority_tpg.random_tie_break);
    cfg.executor.priority_tpg.flow_gate_strength        = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_FLOW_GATE",  static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.flow_gate_strength))));
    cfg.executor.priority_tpg.flow_gate_degree          = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_FLOW_DEGREE", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.flow_gate_degree))));
    cfg.executor.priority_tpg.flow_gate_radius          = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_FLOW_RADIUS", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.flow_gate_radius))));
    cfg.executor.priority_tpg.flow_gate_occ_cap         = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_FLOW_OCC_CAP", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.flow_gate_occ_cap))));
    cfg.executor.priority_tpg.conditional_flow_strength = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_COND_FLOW",   static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.conditional_flow_strength))));
    cfg.executor.priority_tpg.blocked_cap     = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_BLOCKED_CAP",   static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.blocked_cap))));
    cfg.executor.priority_tpg.orient_bonus    = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_ORIENT_BONUS",  static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.orient_bonus))));
    cfg.executor.priority_tpg.conditional_delay_penalty = parse_bool_env("LORR_PRIORITY_TPG_COND_DELAY", cfg.executor.priority_tpg.conditional_delay_penalty);
    cfg.executor.priority_tpg.adaptive_passes_bonus     = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_ADAPTIVE_PASSES", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.adaptive_passes_bonus))));
    cfg.executor.priority_tpg.adaptive_passes_threshold = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_ADAPTIVE_THRESH", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.adaptive_passes_threshold))));
    cfg.executor.priority_tpg.swap_check_degree         = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_SWAP_DEGREE", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.swap_check_degree))));
    cfg.executor.priority_tpg.near_goal_bonus           = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_NEAR_GOAL_BONUS", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.near_goal_bonus))));
    cfg.executor.priority_tpg.near_goal_dist            = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_NEAR_GOAL_DIST", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.near_goal_dist))));
    cfg.executor.priority_tpg.repromote_stopped         = parse_bool_env("LORR_PRIORITY_TPG_REPROMOTE", cfg.executor.priority_tpg.repromote_stopped);
    cfg.executor.priority_tpg.congestion_window         = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_CONGESTION_WINDOW", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.congestion_window))));
    cfg.executor.priority_tpg.density_soften            = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_DENSITY_SOFTEN", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.density_soften))));
    cfg.executor.priority_tpg.density_threshold         = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_DENSITY_THRESH", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.density_threshold))));
    cfg.executor.priority_tpg.momentum_bonus            = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_MOMENTUM_BONUS", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.momentum_bonus))));
    cfg.executor.priority_tpg.jam_avoid_penalty         = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_JAM_AVOID", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.jam_avoid_penalty))));
    cfg.executor.priority_tpg.jam_avoid_threshold       = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_JAM_THRESH", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.jam_avoid_threshold))));
    cfg.executor.priority_tpg.deadend_penalty           = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_DEADEND", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.deadend_penalty))));
    cfg.executor.priority_tpg.lookahead_penalty         = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_LOOKAHEAD_PEN", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.lookahead_penalty))));
    cfg.executor.priority_tpg.lookahead_cells           = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_LOOKAHEAD_CELLS", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.lookahead_cells))));
    cfg.executor.priority_tpg.conditional_flow_degree   = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_COND_FLOW_DEGREE", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.conditional_flow_degree))));
    cfg.executor.priority_tpg.oscillation_penalty       = static_cast<int32_t>(parse_nonneg_uint_env("LORR_PRIORITY_TPG_OSC_PENALTY", static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.oscillation_penalty))));
    cfg.executor.priority_tpg.park_stuck_zone           = parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_PARK_STUCK_ZONE",  cfg.executor.priority_tpg.park_stuck_zone);
    cfg.executor.priority_tpg.park_stuck_ticks          = parse_positive_uint_env("LORR_PRIORITY_TPG_PARK_STUCK_TICKS", cfg.executor.priority_tpg.park_stuck_ticks);
    cfg.executor.priority_tpg.park_stuck_min            = parse_positive_uint_env("LORR_PRIORITY_TPG_PARK_STUCK_MIN",   cfg.executor.priority_tpg.park_stuck_min);
    cfg.executor.priority_tpg.park_top_fraction         = parse_nonneg_double_env("LORR_PRIORITY_TPG_PARK_TOP_FRACTION", cfg.executor.priority_tpg.park_top_fraction);
    cfg.executor.priority_tpg.park_top_hold             = parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_PARK_TOP_HOLD",     cfg.executor.priority_tpg.park_top_hold);
    cfg.executor.priority_tpg.park_top_stuck            = parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_PARK_TOP_STUCK",    cfg.executor.priority_tpg.park_top_stuck);
    cfg.executor.priority_tpg.aisle_meter_saturation   = static_cast<int32_t>(parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_AISLE_METER",           static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.aisle_meter_saturation))));
    cfg.executor.priority_tpg.aisle_meter_lookahead    = static_cast<int32_t>(parse_positive_uint_env("LORR_PRIORITY_TPG_AISLE_METER_LOOKAHEAD", static_cast<uint32_t>(std::max(1, cfg.executor.priority_tpg.aisle_meter_lookahead))));
    cfg.executor.priority_tpg.aisle_meter_hold         = static_cast<int32_t>(parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_AISLE_METER_HOLD",      static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.aisle_meter_hold))));
    cfg.executor.priority_tpg.aisle_meter_cap_pct      = static_cast<int32_t>(parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_AISLE_METER_CAP_PCT",   static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.aisle_meter_cap_pct))));
    cfg.executor.priority_tpg.density_low_soften       = static_cast<int32_t>(parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_DENSITY_LOW_SOFTEN",    static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.density_low_soften))));
    cfg.executor.priority_tpg.density_low_thresh       = static_cast<int32_t>(parse_positive_uint_env("LORR_PRIORITY_TPG_DENSITY_LOW_THRESH",    static_cast<uint32_t>(std::max(1, cfg.executor.priority_tpg.density_low_thresh))));
    cfg.executor.priority_tpg.finalizer_priority_order = parse_bool_env        ("LORR_PRIORITY_TPG_FINALIZER_PRIORITY_ORDER", cfg.executor.priority_tpg.finalizer_priority_order);
    cfg.executor.priority_tpg.flow_order_degree        = static_cast<int32_t>(parse_nonneg_uint_env  ("LORR_PRIORITY_TPG_FLOW_ORDER_DEGREE",     static_cast<uint32_t>(std::max(0, cfg.executor.priority_tpg.flow_order_degree))));
    cfg.executor.priority_tpg.flow_order_age           = static_cast<int32_t>(parse_positive_uint_env("LORR_PRIORITY_TPG_FLOW_ORDER_AGE",        static_cast<uint32_t>(std::max(1, cfg.executor.priority_tpg.flow_order_age))));
    cfg.executor.enable_diag_asserts = parse_bool_env("LORR_EXEC_DIAG_ASSERTS", cfg.executor.enable_diag_asserts);
    cfg.throttle.parking_min_score   = parse_positive_uint_env("LORR_THROTTLE_PARKING_MIN_SCORE", cfg.throttle.parking_min_score);
    cfg.throttle.parking_retreat     = parse_bool_env         ("LORR_THROTTLE_PARKING_RETREAT",   cfg.throttle.parking_retreat);
    cfg.heuristic_matrix.threshold_gib            = parse_positive_uint_env("LORR_HM_THRESHOLD_GIB",             cfg.heuristic_matrix.threshold_gib);
    cfg.heuristic_matrix.manhattan_fallback_cells = parse_positive_uint_env("LORR_HM_MANHATTAN_FALLBACK_CELLS",  cfg.heuristic_matrix.manhattan_fallback_cells);
    cfg.heuristic_matrix.alt_landmarks            = parse_positive_uint_env("LORR_HM_ALT_LANDMARKS",             cfg.heuristic_matrix.alt_landmarks);
    cfg.heuristic_matrix.blockpdb_rotation_aware  = parse_bool_env         ("LORR_HM_BLOCKPDB_ROTATION_AWARE",   cfg.heuristic_matrix.blockpdb_rotation_aware);
    cfg.heuristic_matrix.blockpdb_rotation_block_size = parse_positive_uint_env("LORR_HM_BLOCKPDB_ROTATION_BLOCK_SIZE", cfg.heuristic_matrix.blockpdb_rotation_block_size);
    cfg.heuristic_matrix.cluster_pdb              = parse_bool_env         ("LORR_HM_CLUSTER_PDB",               cfg.heuristic_matrix.cluster_pdb);
    cfg.heuristic_matrix.cluster_size             = parse_positive_uint_env("LORR_HM_CLUSTER_SIZE",              cfg.heuristic_matrix.cluster_size);
    cfg.heuristic_matrix.cluster_compact_grow     = parse_bool_env         ("LORR_HM_CLUSTER_COMPACT_GROW",      cfg.heuristic_matrix.cluster_compact_grow);
    cfg.heuristic_matrix.agent_ball_radius        = parse_positive_uint_env("LORR_HM_AGENT_BALL_RADIUS",         cfg.heuristic_matrix.agent_ball_radius);
    cfg.heuristic_matrix.agent_ball_block_fallback = parse_bool_env        ("LORR_HM_AGENT_BALL_PDB",            cfg.heuristic_matrix.agent_ball_block_fallback);
    cfg.heuristic_matrix.goal_rows                = parse_bool_env         ("LORR_HM_GOAL_ROWS",                 cfg.heuristic_matrix.goal_rows);
    cfg.heuristic_matrix.goal_rows_max            = parse_positive_uint_env("LORR_HM_GOAL_ROWS_MAX",             cfg.heuristic_matrix.goal_rows_max);
    cfg.heuristic_matrix.goal_rows_build_ms       = parse_nonneg_uint_env  ("LORR_HM_GOAL_ROWS_BUILD_MS",        cfg.heuristic_matrix.goal_rows_build_ms);
    cfg.heuristic_matrix.goal_rows_dhm_lambda     = parse_nonneg_double_env("LORR_HM_GOAL_ROWS_DHM_LAMBDA",      cfg.heuristic_matrix.goal_rows_dhm_lambda);
    cfg.heuristic_matrix.goal_rows_dhm_scale      = parse_nonneg_double_env("LORR_HM_GOAL_ROWS_DHM_SCALE",       cfg.heuristic_matrix.goal_rows_dhm_scale);
    cfg.heuristic_matrix.goal_rows_refresh_batch  = parse_nonneg_uint_env  ("LORR_HM_GOAL_ROWS_REFRESH_BATCH",   cfg.heuristic_matrix.goal_rows_refresh_batch);
    cfg.heuristic_matrix.goal_rows_gg_weights     = parse_bool_env         ("LORR_HM_GOAL_ROWS_GG_WEIGHTS",      cfg.heuristic_matrix.goal_rows_gg_weights);
    cfg.heuristic_matrix.goal_rows_game           = parse_bool_env         ("LORR_HM_GOAL_ROWS_GAME",           cfg.heuristic_matrix.goal_rows_game);
    cfg.heuristic_matrix.goal_rows_directed       = parse_bool_env         ("LORR_HM_GOAL_ROWS_DIRECTED",       cfg.heuristic_matrix.goal_rows_directed);
    cfg.heuristic_matrix.goal_rows_half           = parse_bool_env         ("LORR_HM_GOAL_ROWS_HALF",           cfg.heuristic_matrix.goal_rows_half);

    // Per-test enable/disable. Имена env'ов соответствуют test_type_to_string()
    // в snake_case: LORR_TEST_FULFILL_A, LORR_TEST_ROOM_B, LORR_TEST_RAND и т.д.
    cfg.tests.fulfill_a          = parse_bool_env("LORR_TEST_FULFILL_A", cfg.tests.fulfill_a);
    cfg.tests.fulfill_b          = parse_bool_env("LORR_TEST_FULFILL_B", cfg.tests.fulfill_b);
    cfg.tests.fulfill_c          = parse_bool_env("LORR_TEST_FULFILL_C", cfg.tests.fulfill_c);
    cfg.tests.room_a             = parse_bool_env("LORR_TEST_ROOM_A",    cfg.tests.room_a);
    cfg.tests.room_b             = parse_bool_env("LORR_TEST_ROOM_B",    cfg.tests.room_b);
    cfg.tests.room               = parse_bool_env("LORR_TEST_ROOM",      cfg.tests.room);
    cfg.tests.rand               = parse_bool_env("LORR_TEST_RAND",      cfg.tests.rand);
    cfg.tests.maze_a             = parse_bool_env("LORR_TEST_MAZE_A",    cfg.tests.maze_a);
    cfg.tests.maze_b             = parse_bool_env("LORR_TEST_MAZE_B",    cfg.tests.maze_b);
    cfg.tests.maze               = parse_bool_env("LORR_TEST_MAZE",      cfg.tests.maze);
    cfg.tests.simple             = parse_bool_env("LORR_TEST_SIMPLE",    cfg.tests.simple);
    cfg.tests.tunnel             = parse_bool_env("LORR_TEST_TUNNEL",    cfg.tests.tunnel);
    cfg.tests.iron               = parse_bool_env("LORR_TEST_IRON",      cfg.tests.iron);
    cfg.tests.orz                = parse_bool_env("LORR_TEST_ORZ",       cfg.tests.orz);
    cfg.tests.bos                = parse_bool_env("LORR_TEST_BOS",       cfg.tests.bos);
    cfg.tests.apply_to_undefined = parse_bool_env("LORR_TEST_UNDEFINED", cfg.tests.apply_to_undefined);

    cfg.world.observe                             = parse_bool_env          ("LORR_WORLD_OBSERVE",                cfg.world.observe);
    cfg.world.full_state                          = parse_bool_env          ("LORR_WORLD_FULL_STATE",             cfg.world.full_state);
    cfg.world.predict_delay                       = parse_enum_env          ("LORR_PREDICT_DELAY_MODEL",          cfg.world.predict_delay, string_to_predict_delay_model, predict_delay_model_to_string);
    // Легаси-алиас LORR_PREDICT_DELAY_PREFIX (числовой, до рефакторинга в enum):
    // -1 → PESSIMISTIC (рецепт отката submission/73), -2/-3 → SMART, >=0 → OPTIMISTIC.
    // Новый LORR_PREDICT_DELAY_MODEL сильнее алиаса.
    if (std::getenv("LORR_PREDICT_DELAY_MODEL") == nullptr) {
        if (const char *legacy = std::getenv("LORR_PREDICT_DELAY_PREFIX");
                legacy != nullptr && legacy[0] != '\0') {
            const int legacy_value = std::atoi(legacy);
            if (legacy_value == -1) {
                cfg.world.predict_delay = PredictDelayModel::PESSIMISTIC;
            } else if (legacy_value < 0) {
                cfg.world.predict_delay = PredictDelayModel::SMART;
            } else {
                cfg.world.predict_delay = PredictDelayModel::OPTIMISTIC;
            }
            LOG(GENERAL, WARN, "[straple_config] LORR_PREDICT_DELAY_PREFIX=", legacy_value,
                " устарел -> world.predict_delay=", cfg.world.predict_delay,
                " (используйте LORR_PREDICT_DELAY_MODEL)");
        }
    }
    cfg.world.predict_guard                       = parse_bool_env          ("LORR_PREDICT_GUARD",                cfg.world.predict_guard);
    cfg.world.predict_stale_flush                 = parse_bool_env          ("LORR_PREDICT_STALE_FLUSH",          cfg.world.predict_stale_flush);
    cfg.world.validate                            = parse_bool_env          ("LORR_WORLD_VALIDATE",               cfg.world.validate);

    // Phase-2 continuous_hard_commit И Phase-3 planner.fresh_goals читают World → нужен
    // включённый observe-хук; full_state (полный снимок, Phase 4) снимается ВНУТРИ
    // observe_tick → тоже требует observe. Держим Phase-1 world-хук байт-в-байт (свой
    // default OFF); включаем его ТОЛЬКО когда потребитель активен, чтобы commit_view()/
    // full_state() отдавали заполненный снимок. Все выключены → ветка не срабатывает →
    // world.observe остаётся своим дефолтом → байт-в-байт flagship.
    if (cfg.scheduler.continuous_hard_commit || cfg.planner.fresh_goals
            || cfg.world.full_state) {
        cfg.world.observe = true;
    }

    cfg.threads                                   = parse_positive_uint_env("LORR_THREADS",                      cfg.threads);
    if (cfg.planner.pepibtx_lns2.threads == 0) {
        cfg.planner.pepibtx_lns2.threads = cfg.threads;
    }

    return cfg;
}

} // namespace
} // namespace config

namespace {

config::Config &mutable_config_instance() {
    static config::Config cfg = config::build_from_env();
    return cfg;
}

} // namespace

const config::Config &get_config() {
    return mutable_config_instance();
}

void set_planner_mode(PlannerMode mode) {
    mutable_config_instance().planner.mode = mode;
}

void set_planner_type(PlannerType type) {
    mutable_config_instance().planner.type = type;
}

void set_epibt_depth(uint32_t depth) {
    mutable_config_instance().planner.epibt.depth = depth;
}

void set_step_lead_ticks(int ticks) {
    mutable_config_instance().planner.step_lead_ticks = ticks;
}

void set_epibtx_inherit_bonus(double bonus) {
    mutable_config_instance().planner.epibtx.inherit_bonus = bonus;
}

void set_epibtx_robot_power_exponent(double exponent) {
    mutable_config_instance().planner.epibtx.robot_power_exponent = exponent;
}

void set_epibtx_obj_uniform_power(bool enable) {
    mutable_config_instance().planner.epibtx.obj_uniform_power = enable;
}

void set_epibtx_heat_priority_lambda(double lambda) {
    mutable_config_instance().planner.epibtx.heat_priority_lambda = lambda;
}

void set_epibtx_dist_compress_scale(double scale) {
    mutable_config_instance().planner.epibtx.dist_compress_scale = scale;
}

void set_epibtx_ap_delay_lambda(double lambda) {
    mutable_config_instance().planner.epibtx.ap_delay_lambda = lambda;
}

void set_epibtx_ap_let_lambda(double lambda) {
    mutable_config_instance().planner.epibtx.ap_let_lambda = lambda;
}

void set_epibtx_ap_stuck_lambda(double lambda) {
    mutable_config_instance().planner.epibtx.ap_stuck_lambda = lambda;
}

void set_epibtx_tflow_congestion(double lambda) {
    auto &epibt = mutable_config_instance().planner.epibt;
    epibt.tflow_presence = true;
    epibt.tflow_follow = true;
    epibt.tflow_congestion_penalty_lambda = lambda;
}

void set_epibtx_mobj_arrive_lambda(double lambda) {
    mutable_config_instance().planner.epibtx.mobj_arrive_lambda = lambda;
}

void set_epibtx_congestion_disabled() {
    auto &epibtx = mutable_config_instance().planner.epibtx;
    if (std::getenv("LORR_EPIBTX_DIJKSTRA_LAMBDA") == nullptr) {
        epibtx.dijkstra_lambda = 0.0;
    }
    if (std::getenv("LORR_EPIBTX_STUCK_LAMBDA") == nullptr) {
        epibtx.stuck_lambda = 0.0;
    }
    if (std::getenv("LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA") == nullptr) {
        epibtx.dijkstra_anticipatory_lambda = 0.0;
    }
}

void set_scheduler_mode(SchedulerMode mode) {
    mutable_config_instance().scheduler.mode = mode;
}

void set_scheduler_reassign(bool enable) {
    mutable_config_instance().scheduler.enable_reassign = enable;
}

void set_topk_source_weight(uint32_t source_weight) {
    mutable_config_instance().scheduler.topk_hungarian_greedy.source_weight = source_weight;
}

void set_scheduler_active_nearest_fraction(double fraction) {
    mutable_config_instance().scheduler.active_nearest_fraction = fraction;
}

void set_scheduler_spread_active_zone(uint32_t zone) {
    mutable_config_instance().scheduler.spread_active_zone = zone;
}

void set_scheduler_component_lambda(double lambda) {
    mutable_config_instance().scheduler.component_lambda = lambda;
}

void set_scheduler_type(SchedulerType type) {
    mutable_config_instance().scheduler.type = type;
}

bool is_test_enabled(TestType test) {
    const auto &t = get_config().tests;
    switch (test) {
        case TestType::FULFILL_A: return t.fulfill_a;
        case TestType::FULFILL_B: return t.fulfill_b;
        case TestType::FULFILL_C: return t.fulfill_c;
        case TestType::ROOM_A:    return t.room_a;
        case TestType::ROOM_B:    return t.room_b;
        case TestType::ROOM:      return t.room;
        case TestType::RAND:      return t.rand;
        case TestType::MAZE_A:    return t.maze_a;
        case TestType::MAZE_B:    return t.maze_b;
        case TestType::MAZE:      return t.maze;
        case TestType::SIMPLE:    return t.simple;
        case TestType::TUNNEL:    return t.tunnel;
        case TestType::IRON:      return t.iron;
        case TestType::ORZ:       return t.orz;
        case TestType::BOS:       return t.bos;
        case TestType::UNDEFINED: return t.apply_to_undefined;
        case TestType::NUM:       return false;
    }
    return false;
}

bool is_test_enabled() {
    return is_test_enabled(get_test_type());
}

void dump_config() {
    const config::Config &c = get_config();
    const auto &p = c.planner;
    const auto &e = p.epibt;
    const auto &x = p.epibtx;
    const auto &s = c.scheduler;
    const auto &hm = c.heuristic_matrix;
    const auto &pt = c.executor.priority_tpg;
    const auto &t = c.tests;

    // Сводка: что вообще выбрано.
    LOG(GENERAL, INFO, "──────── Straple config ────────");
    LOG(GENERAL, INFO, "  test      = ", get_test_type(), "   threads = ", c.threads);
    LOG(GENERAL, INFO, "  planner   = ", p.type, "  (mode ", p.mode, ")");
    LOG(GENERAL, INFO, "  scheduler = ", s.type, "  (mode ", s.mode, ")");
    LOG(GENERAL, INFO, "  executor  = ", c.executor.type);
    LOG(GENERAL, INFO, "  guidance  = ", c.guidance.type, "   priority_field = ", c.priority_field.type);

    // Параметры основных подсистем.
    LOG(GENERAL, INFO,"  epibt     : depth=", e.depth, " revisit=", e.revisit,
        " op_weight{lambda=", e.op_weight_lambda, " agg=", e.op_weight_agg, " gamma=", e.op_weight_gamma, "}",
        " multi_conflict=", e.multi_conflict);
    LOG(GENERAL, INFO,"  epibtx    : delay=", x.enable_delay_handling, " op_inherit=", x.op_inherit,
        " inherit_bonus=", x.inherit_bonus, " solve_passes=", x.solve_passes, " single_pass=", x.single_pass,
        " bargaining=", x.bargaining, " gait_tiebreak=", x.gait_tiebreak, " drop_desired_tiebreak=", x.drop_desired_tiebreak, " op_type_neutral=", x.op_type_neutral, " leading_rot_pen=", x.leading_rotate_penalty, " preorient_pen=", x.preorient_penalty, " momentum=", x.momentum_bonus, " term_facing=", x.terminal_facing_bonus, " obj_profile{mode=", x.obj_profile_mode, " beta=", x.obj_profile_beta, " kappa=", x.obj_profile_kappa, "}", " hit_tail_mode=", x.hit_tail_mode, " robot_power_exp=", x.robot_power_exponent,
        " resv_mode=", x.reservation_mode);
    LOG(GENERAL, INFO,"  scheduler : reassign=", s.enable_reassign, " cap=", s.reassign_cap,
        " bg_guard=", s.bg_reassign_guard, " bg_tl_ms=", s.background_time_limit_ms,
        " step_stretch=", s.step_stretch, " bg_fresh_wait_ms=", s.bg_fresh_wait_ms);
    LOG(GENERAL, INFO,"  world     : predict_delay=", c.world.predict_delay,
        " guard=", c.world.predict_guard, " stale_flush=", c.world.predict_stale_flush,
        " validate=", c.world.validate, " observe=", c.world.observe);
    LOG(GENERAL, INFO,"  exec.tpg  : dist=", pt.dist_weight, " staged=", pt.staged_weight,
        " age=", pt.age_weight, " delay=", pt.delay_weight, " swap_check=", pt.enable_swap_check,
        " max_passes=", pt.max_passes,
        " flow_gate{str=", pt.flow_gate_strength, " deg=", pt.flow_gate_degree,
        " r=", pt.flow_gate_radius, " cap=", pt.flow_gate_occ_cap, "}",
        " cond_flow=", pt.conditional_flow_strength,
        " blocked_cap=", pt.blocked_cap, " orient_bonus=", pt.orient_bonus,
        " cond_delay=", pt.conditional_delay_penalty,
        " adaptive_passes{bonus=", pt.adaptive_passes_bonus,
        " thr=", pt.adaptive_passes_threshold, "}",
        " swap_degree=", pt.swap_check_degree,
        " near_goal{bonus=", pt.near_goal_bonus, " dist=", pt.near_goal_dist, "}",
        " repromote=", pt.repromote_stopped,
        " congestion_window=", pt.congestion_window,
        " density{soften=", pt.density_soften, " thr=", pt.density_threshold, "}",
        " momentum=", pt.momentum_bonus,
        " jam_avoid{pen=", pt.jam_avoid_penalty, " thr=", pt.jam_avoid_threshold, "}",
        " deadend=", pt.deadend_penalty,
        " lookahead{pen=", pt.lookahead_penalty, " cells=", pt.lookahead_cells, "}",
        " cond_flow_degree=", pt.conditional_flow_degree,
        " osc_penalty=", pt.oscillation_penalty);
    LOG(GENERAL, INFO,"  hm        : threshold_gib=", hm.threshold_gib, " manhattan_fallback=", hm.manhattan_fallback_cells,
        " alt_landmarks=", hm.alt_landmarks, " cluster_pdb=", hm.cluster_pdb, " cluster_size=", hm.cluster_size,
        " blockpdb_rot=", hm.blockpdb_rotation_aware, " agent_ball_radius=", hm.agent_ball_radius,
        " agent_ball_block_fallback=", hm.agent_ball_block_fallback,
        " goal_rows{on=", hm.goal_rows, " game=", hm.goal_rows_game, " directed=", hm.goal_rows_directed, " half=", hm.goal_rows_half,
        " max=", hm.goal_rows_max,
        " build_ms=", hm.goal_rows_build_ms, " dhm_lambda=", hm.goal_rows_dhm_lambda,
        " dhm_scale=", hm.goal_rows_dhm_scale, " refresh=", hm.goal_rows_refresh_batch, "}");

    // Детальные tuning-группы + per-scheduler параметры + флаги тестов.
    LOG(GENERAL, INFO,"  epibtx.stuck   : lambda=", x.stuck_lambda, " decay=", x.stuck_decay,
        " threshold=", x.stuck_threshold, " cap=", x.stuck_cap, " radius=", x.stuck_radius,
        " random_only=", x.stuck_random_only);
    LOG(GENERAL, INFO,"  epibtx.dijkstra: lambda=", x.dijkstra_lambda, " scale=", x.dijkstra_scale,
        " recompute_every=", x.dijkstra_recompute_every, " budget_ms=", x.dijkstra_budget_ms,
        " warehouse=", x.dijkstra_warehouse, " city=", x.dijkstra_city, " city_lambda=", x.dijkstra_city_lambda,
        " partition=", x.dijkstra_partition, " random_only=", x.dijkstra_random_only);
    LOG(GENERAL, INFO,"  epibt.tflow    : lambda=", e.tflow_lambda, " guide=", e.tflow_guide,
        " replace_hm=", e.tflow_replace_hm, " deadline_ms=", e.tflow_deadline_ms, " recompute_every=", e.tflow_recompute_every);
    LOG(GENERAL, INFO,"  sched.greedy   : source_weight=", s.greedy.source_weight);
    LOG(GENERAL, INFO,"  sched.topk     : lookahead_k=", s.topk_hungarian_greedy.lookahead_k,
        " lookahead_pct=", s.topk_hungarian_greedy.lookahead_pct, " dhm_lambda=", s.topk_hungarian_greedy.dhm_lambda,
        " dhm_budget_ms=", s.topk_hungarian_greedy.dhm_budget_ms);
    LOG(GENERAL, INFO,"  tests          : fulfill[A=", t.fulfill_a, " B=", t.fulfill_b, " C=", t.fulfill_c,
        "] room[A=", t.room_a, " B=", t.room_b, " gen=", t.room, "] rand=", t.rand,
        " maze[A=", t.maze_a, " B=", t.maze_b, " gen=", t.maze, "] simple=", t.simple, " tunnel=", t.tunnel,
        " iron=", t.iron, " orz=", t.orz, " bos=", t.bos, " undef=", t.apply_to_undefined);
}

} // namespace straple

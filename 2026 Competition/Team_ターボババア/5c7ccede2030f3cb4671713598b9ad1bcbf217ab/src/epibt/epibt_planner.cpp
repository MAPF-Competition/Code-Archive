#include <epibt_planner.hpp>

#include <Objects/Environment/environment.hpp>
#include <Planner/eplanner.hpp>
#include <settings.hpp>

#include <cstdlib>
#include <string>

namespace epibt {

    namespace {

        MapType family_from_token(const std::string &token) {
            if (token == "maze") return MapType::MAZE;
            if (token == "random") return MapType::RANDOM;
            if (token == "room") return MapType::ROOM;
            if (token == "warehouse") return MapType::WAREHOUSE;
            if (token == "sortation") return MapType::SORTATION;
            if (token == "city") return MapType::CITY;
            if (token == "game") return MapType::GAME;
            return MapType::NONE;
        }

        // EPIBT_MAPS: comma-separated "+family" / "-family" edits to the
        // default enabled set, e.g. EPIBT_MAPS=+random,+room or
        // EPIBT_MAPS=-maze,+warehouse. Families: maze, random, room,
        // warehouse, sortation, city, game. Unset (evaluation) keeps the
        // shipped defaults; malformed tokens are ignored.
        bool epibt_enabled_for(MapType type) {
            // shipped default: maze only.
            // RANDOM/ROOM: -26.5%/-10.5% vs fallback at 1500 ticks (jobs=1,
            // 3 reps) with high variance — congestion collapse without the
            // per-map guidance + agent caps the 2024 entry hand-tuned. The
            // regenerated overlays (EPIBT_GUIDE) + EPIBT_MAX_ACTIVE exist to
            // re-test this; flip the default only after benches prove a win.
            // WAREHOUSE: measured -12.3% @1500 ticks and -35% @5000 ticks vs
            // the guided-PIBT fallback (no long-horizon inversion) — the
            // corridor grid needs retuned guidance before EPIBT can pay here.
            bool enabled = (type == MapType::MAZE);

            const char *spec = std::getenv("EPIBT_MAPS");
            if (spec == nullptr) {
                return enabled;
            }
            std::string s(spec);
            for (size_t i = 0; i < s.size();) {
                size_t j = s.find(',', i);
                if (j == std::string::npos) {
                    j = s.size();
                }
                std::string token = s.substr(i, j - i);
                i = j + 1;
                if (token.size() < 2 || (token[0] != '+' && token[0] != '-')) {
                    continue;
                }
                if (family_from_token(token.substr(1)) == type) {
                    enabled = (token[0] == '+');
                }
            }
            return enabled;
        }

    }// namespace

    bool is_epibt_map(const SharedEnvironment *env) {
        if (!epibt_enabled_for(detect_map_type(*env))) {
            return false;
        }
        // Server comb-v8: EPIBT won maze-B (+52% vs stock) but LOST maze-A
        // (64 vs 135 tasks; 32x32, 40 agents) — on tiny mazes the guided-PIBT
        // fallback replans the whole team every episode and dominates.
        // Family gating is too coarse; require a minimum map size.
        // EPIBT_MIN_CELLS overrides (default 1025 = excludes 32x32 maze-A).
        static const long min_cells = [] {
            const char *s = std::getenv("EPIBT_MIN_CELLS");
            return s ? atol(s) : 1025L;
        }();
        return (long) env->rows * env->cols >= min_cells;
    }

    void initialize(SharedEnvironment *env, int /*preprocess_time_limit*/) {
        init_environment(*env);
    }

    void plan(SharedEnvironment *env, int time_limit, Plan &plan) {
        TimePoint end_time = env->plan_start_time + Milliseconds(time_limit - 50);

        update_environment(*env);

        // number of actions the simulator wants staged per agent, clamped in
        // EPlanner to the operation depth (5); if the config ever asks for
        // more, the executor idle-fills the remainder of the window.
        int num_steps = env->min_planner_communication_time / (env->action_time * env->max_counter) + 1;
        if (num_steps < 1) {
            num_steps = 1;
        }

        static EPlanner eplanner(env);
        plan.actions = eplanner.plan(end_time, static_cast<uint32_t>(num_steps));
    }

}// namespace epibt

#pragma once

#include <cstdint>
#include <fstream>
#include <iostream>
#include <set>

// поиск по [KEK], чтобы найти всякие моменты

//#define ENABLE_DEFAULT_PLANNER

//#define ENABLE_DEFAULT_SCHEDULER

//#define ENABLE_TRIVIAL_SCHEDULER

//#define ENABLE_SMART_PLANNER

//#define ENABLE_ASSERT

#define ENABLE_PIBTS

//#define ENABLE_PMPS

//#define ENABLE_DHM

//#define ENABLE_DHMR

#define ENABLE_GG

// при завершении программы вызывает tools.cpp::build_meta_info в driver.cpp
//#define BUILD_META_INFO

#define PRINT(args...) // do { args } while(0)

#define ENABLE_PIBTS_ANNEALING

#define ENABLE_PIBTS_TRICK

//#define ENABLE_PHANTOM_SCHEDULE

//#define ENABLE_SCHEDULER_TRICK

#define ENABLE_SCHEDULER_CHANGE_TASK

//#define ENABLE_DEFAULT_SCHEDULER_TRICK

//#define ENABLE_GG_SOLVER

#define DISABLE_AGENTS

//#define DISABLE_LATE_AGENTS

//#define ENABLE_GUIDANCE_PATH_PLANNER

static constexpr uint32_t MAX_CONST = 10'000'000;

// Runtime-derived worker thread count: min(24, hardware_concurrency() - 4),
// at least 1. The simulator, executor and scheduler run concurrently with the
// planner in the 2026 kit, so we leave headroom instead of the 2024 hardcoded 32.
extern const uint32_t THREADS;

// if -1, then use timer
// else use steps, without timer
static constexpr uint32_t PIBTS_STEPS = -1;

static constexpr uint32_t DHM_REBUILD_TIMELIMIT = 0;

static constexpr uint32_t DHM_REBUILD_COUNT = 0;

static constexpr uint32_t SCHEDULER_REBUILD_DP_TIME = 350;

static constexpr uint32_t SCHEDULER_TRIV_SOLVE_TIME = 150;

static constexpr uint32_t SCHEDULER_TRICK_TIME = 350;

static constexpr uint32_t SCHEDULER_LNS_TIME = 0;

static constexpr uint32_t INVALID_DIST = 0;

static constexpr uint32_t PHANTOM_AGENT_AVAILABLE_DIST = 30;

static constexpr uint32_t MAX_AGENTS_NUM = 10'000;

uint32_t &get_unique_id();

// 2026 port knobs (env vars, read once):
//
// EPIBT_GUIDE — guidance source for the RANDOM/ROOM families (default 1):
//   0 = uniform weights (no per-map guidance)
//   1 = generated one-way arrow overlay via GraphGuidance(GuidanceMap) — the
//       mechanism the NMS 2024 winning binary used on the random map
//   2 = soft parity lanes (the scripts/gen_weight_random.py scheme: preferred
//       direction weight 1, opposite 3, everything else 2)
// Other families are unaffected (maze stays uniform, warehouse keeps its grid
// masks).
uint32_t get_epibt_guide_mode();

// EPIBT_MAX_ACTIVE — port of the NMS max_task_assigned cap (default 0 =
// uncapped): only the n agents closest to their targets (guidance-weighted
// task distance) keep their targets; the rest are disabled — PIBTS gives them
// score power 0 and their preferred operation is to stay out of the way
// (see robot_handler.cpp DISABLE_AGENTS and pibts.cpp is_disable()).
uint32_t get_epibt_max_active();

// File printing disabled for the 2026 port: no writes to printer.txt or any
// other relative-path file are allowed at evaluation time.
//#define ENABLE_FILEPRINT

struct Printer {
    [[nodiscard]] std::ofstream &get() const;
};

template<typename T>
Printer operator<<(Printer printer, const T &value) {
#ifdef ENABLE_FILEPRINT
    printer.get() << value;
    std::cout << value;
#else
    std::cout << value;
#endif
    return printer;
}

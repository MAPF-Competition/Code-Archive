#pragma once
#include "Tasks.h"
#include "SharedEnv.h"

// ============================================================================
// TaskScheduler - Scheduler Track implementation
//
// Track: LoRR 2026 Task Scheduling Track.
// This file IS in the modifiable set for the Scheduling Track per
// Evaluation_Environment.md (the unmodifiable list excludes
//   inc/TaskScheduler.h, src/TaskScheduler.cpp).
//
// API signatures match the start-kit base class exactly (cannot change per
// Prepare_Your_Submission.md "do not change API signatures").
// ============================================================================

class TaskScheduler
{
    public:
        static constexpr bool TEACHER_ENABLED = true;
        static constexpr long GLOBAL_ASSIGNMENT_CONTINUITY_BONUS = 8;
        static constexpr long GLOBAL_ASSIGNMENT_STEAL_MARGIN = 4;
        static constexpr long GLOBAL_ASSIGNMENT_STEAL_MARGIN_DIVISOR = 20;
        static constexpr long GAME_CONGESTION_COEF = 100;

        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);
};

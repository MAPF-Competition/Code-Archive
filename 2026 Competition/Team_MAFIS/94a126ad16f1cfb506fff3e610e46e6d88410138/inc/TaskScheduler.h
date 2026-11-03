#pragma once
#include "Tasks.h"
#include "SharedEnv.h"

#include "lorr_lib/Preprocess.h"
#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/CandidatePruner.h"
#include "lorr_lib/Assignment.h"
#include "lorr_lib/LNSRepair.h"
#include "lorr_lib/SchedulerConfig.h"
#include "lorr_lib/OnlineDelayEstimator.h"

#include <memory>


class TaskScheduler
{
    public:
        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

    private:
        // lorr_lib integration
        lorr::PrecomputedData pd_;
        std::unique_ptr<lorr::CandidatePruner> pruner_;
        std::unique_ptr<lorr::OnlineDelayEstimator> delay_est_;
        lorr::SchedulerParams params_;
        std::vector<int> prev_assignment_;
        bool lorr_initialized_ = false;
};

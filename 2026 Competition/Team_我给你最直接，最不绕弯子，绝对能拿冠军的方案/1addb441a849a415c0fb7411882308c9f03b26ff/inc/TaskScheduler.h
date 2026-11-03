#pragma once
#include "Tasks.h"
#include "SharedEnv.h"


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
        static const int NUM_ROW_ZONES = 5;
        static const int NUM_COL_ZONES = 5;
        static const int NUM_ZONES = NUM_ROW_ZONES * NUM_COL_ZONES;
        std::vector<int> loc_to_zone;
        std::vector<double> zone_congestion;
        double cross_zone_penalty = 20.0;

        void computeZones();
        void updateZoneCongestion();
        inline int getZone(int location) const {
            return loc_to_zone[location];
        }
        inline bool isAdjacentZone(int z1, int z2) const {
            int r1 = z1 / NUM_COL_ZONES, c1 = z1 % NUM_COL_ZONES;
            int r2 = z2 / NUM_COL_ZONES, c2 = z2 % NUM_COL_ZONES;
            return std::abs(r1 - r2) <= 1 && std::abs(c1 - c2) <= 1;
        }
        int getPrefixCongestedCost(int agent_loc, int task_id) const;
};

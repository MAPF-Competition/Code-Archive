#ifndef MY_SCHEDULER
#define MY_SCHEDULER

#include "Types.h"
#include "SharedEnv.h"
#include "heuristics.h"
#include <random>
#include <thread>
#include "map_utils/MapUtils.h"
#include "my_scheduler/Solver.h"

static constexpr int FREE { 0 };
static constexpr int ASSIGNED { 1 };
static constexpr int BUSY { 2 };

struct SchAgent {
    int state {FREE};
    bool bidder {true};
    int taskId {-1};
    int firstErrand {-1};
    int lastErrand {-1};
    vector<int> errands;
}; 

class MyScheduler
{
    public:
        MyScheduler(SharedEnvironment* _env): env(_env){
            schedulerMaputils = new MapUtils(env);
            orderMaputils = new MapUtils(env);
            plannerMaputils = new MapUtils(env);
        };
        ~MyScheduler(){delete env;};

        void initialize(int preprocess_time_limit);
        void plan(int time_limit, std::vector<int> & proposed_schedule);

        virtual void setMaputils(MapUtils* schedulerMaputils, MapUtils* orderMaputils, MapUtils* plannerMaputils);

        bool roomIn {false};

    private:
        const unsigned int threadCnt {std::thread::hardware_concurrency()};
        int agentsPerThread;
        int remainingAgents;
        SharedEnvironment* env;
        MapUtils* schedulerMaputils;
        MapUtils* orderMaputils;
        MapUtils* plannerMaputils;
        std::unordered_set<int> free_agents;
        std::unordered_set<int> selected_free_agents;
        std::unordered_set<int> free_tasks;
        std::unordered_set<int> selected_free_tasks;
        std::unordered_set<int> sprint_free_tasks;
        std::unordered_set<int> unassigned_tasks;
        std::unordered_set<int> sprint_unassigned_tasks;
        std::unordered_set<int> catA_tasks = {} ;
        std::unordered_set<int> catB_tasks = {} ;
        std::unordered_map<int,int> free_task_makespans;
        std::unordered_map<int,bool> free_task_processed_states;
        std::vector<SchAgent> agentsById;
        bool city = false; bool game = false; bool random = false; bool iron = false; bool maze = false; bool room = false; bool whLarge = false; bool whSmall = false;
        int agentLimit;
        int maxTaskLimit;
        int freeAgentsLimit;
        int taskLimitFactor;
        int minPlanSteps;
        int rotate;
        bool makespanManhattan {false};
        // bool makespanWithLoad {true};
        std::vector<int> load;

        std::vector<int> findOptimalAssignment(std::vector<int> selectedAgents, bool only_unassigned);

        bool roomFirstThird(int location); 
        bool ironBackyard(int location); 
        bool mazeBackyard(int location); 
        bool bostonBackyard(int location); 
        bool orzCenter(int location); 
        int getMakespan(int taskId); 
        void eraseFreeTask(int taskId); 
        void assignTaskToAgent(int taskId, int agentId, std::vector<int> & proposed_schedule); 
        void finalizeTaskAssignmentToAgent(int taskId, int agentId);
        void deassignTaskFromAgent(int agentId, std::vector<int> & proposed_schedule); 

        // optimal assignments
        Solver scheduleSolver;
};
#endif
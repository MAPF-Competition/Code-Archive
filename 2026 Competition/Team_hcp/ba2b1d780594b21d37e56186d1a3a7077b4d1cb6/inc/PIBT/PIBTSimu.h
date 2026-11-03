#ifndef PIBTSIMU_H
#define PIBTSIMU_H

#include <vector>
#include <map>
#include <thread>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "PIBT/Agent.h"
#include "map_utils/MapUtils.h"
#include "RRA_star/RRAstar.h"

class PIBTSimu {
public:
    PIBTSimu(SharedEnvironment* _env): env(_env) { }
    ~PIBTSimu() {delete env; } ;  // maputils and heuristicPool are not deleted, because the python interface gives error  !!!!

    void initialize(int preprocess_time_limit);
    void nextStep(int timeLimit, std::vector<std::vector<Action>>& actions);

    virtual void setMaputils(MapUtils* schedulerMaputils, MapUtils* orderMaputils, MapUtils* plannerMaputils);

private:
    const unsigned int threadCnt {std::thread::hardware_concurrency()};
    int agentsPerThread;
    int remainingAgents;
    std::vector<Agent*> agents;
    SharedEnvironment* env;
    std::vector<Agent*> agentsById;
    std::vector<std::vector<int>> reservations;
    std::vector<std::vector<int>> agentNextLocs;
    std::vector<std::vector<int>> agentLocs;
    std::vector<std::vector<int>> agentOrientations;
    MapUtils* schedulerMaputils;
    MapUtils* orderMaputils;
    MapUtils* plannerMaputils;
    // RRAstarPool* heuristicPool;
    int minPlanSteps;

    bool getNextLoc(Agent* const a, Agent* const b, int step, int root, bool & deadLockLoop);
    bool noLoop = false;
    Action getNextAction(std::vector<Action>& actions, std::vector<bool>& visited, Agent* const a, int step);

    void calculateGoalDistances();

    bool city = false; bool game = false; bool random = false; bool iron = false; bool maze = false; bool room = false; bool whLarge = false; bool whSmall = false;
    int toggle {-1};
    bool persistentNextLoc = false;
    bool roomIn = false;

    std::vector<std::vector<int>> retry;
    int maxRetry {1};

    bool bagA(int loc);
    bool bagB(int loc);
    bool bagC(int loc);
    bool bagAIn(int step, std::vector<std::vector<int>> &reservations);
    bool bagAOut(int step, std::vector<std::vector<int>> &reservations);

    bool roomFirstThird(int loc);

};

#endif // PIBTSIMU_H
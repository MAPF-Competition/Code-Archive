#ifndef AGENT_H
#define AGENT_H

#include "SharedEnv.h"
#include "RRA_star/RRAstar.h"
#include "map_utils/MapUtils.h"

class Agent {
public:
    const int id;
    double p {-1};
    int nextLoc {-1};

    const double priority;

    int pushedCount {0};
    double pushedP {-1};
    double pBoost {0};

    Agent(int _id, double _p, SharedEnvironment* _env, MapUtils* _maputils): id(_id), priority(_p), heuristic(_env, _maputils), env(_env), maputils(_maputils) { }

    void setGoal();
    int getGoal() const { return goal; }
    int getLoc() const;
    int getDir() const;
    bool isNewGoal() const;
    // void boostPriority() { p -= 1000; }
    void boostPriority() { p = p - maputils->deadEndMap[getLoc()] * 1000; }    // boost priority according to deadlock depth so that the deeper agents can escape
    void resetPriority() { p = priority + goalDist; }
    void resetPriorityIntentionP() { p = priority; }                           // reset for IntentionP priority

    std::vector<std::pair<int,int>> getNeighborsWithDist(int loc, int dir);
    void calculateNeighborDists();

    int getCompletedTaskCnt() const { return completedTaskCnt; }
    int getClosedCnt() const { return closedSum; }


private:
    SharedEnvironment* env;
    MapUtils* maputils;
    RRAstar heuristic;
    int goal {-1};
    int goalDist {env->cols + env->rows}; // agents without goal should have the lowest priority = goalDist plus the random value
    std::list<int>::const_iterator nextArea;
    std::list<int>::const_iterator endArea;

    int closedPerTask {0};
    int closedSum {0};
    int completedTaskCnt {0};

    void initializeHeuristic(int areaFrom, int areaTo);
    void setArea();
};

#endif // AGENT_H
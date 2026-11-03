#include <chrono>   
#include "PIBT/Agent.h"

void Agent::setGoal() {
    if (env->goal_locations[id].empty()) {
        goal = getLoc();
    }
    else {
        goal = env->goal_locations[id].front().first;
    }
    int areaFrom {maputils->areaMap[getLoc()]};
    int areaTo {maputils->areaMap[goal]};
    nextArea = maputils->basePointDistances[areaFrom][areaTo].second.cbegin();
    endArea = maputils->basePointDistances[areaFrom][areaTo].second.cend();

    if (!env->goal_locations[id].empty()) {
        initializeHeuristic(areaFrom, areaTo);
    } 

    if (env->curr_timestep > 0) {
        closedSum += closedPerTask;
        closedPerTask = 0;
        ++completedTaskCnt;
    }

    if (env->goal_locations[id].empty()) {
        goalDist = env->map.size();    // agents without goal should have the lowest priority = goalDist plus the random value
    }
    else {
        goalDist = maputils->basePointDistances[areaFrom][areaTo].first + heuristic.abstractDist(getLoc(), getDir());
    };  
    // if (maputils->deadEndMap[getLoc()] != MapUtils::DEADLOC)  // we reset the priority only if the agent is not in a deadlock street, because the deadlock needs the high priority
    if (maputils->deadEndMap[getLoc()] < MapUtils::DEADLOC)  // we reset the priority only if the agent is not in a deadlock street, because the deadlock needs the high priority
        resetPriority();
}

void Agent::setArea() {
    int areaFrom {maputils->areaMap[getLoc()]};

    if (nextArea != endArea && areaFrom == *nextArea) {
        int areaTo {maputils->areaMap[goal]}; 
        initializeHeuristic(areaFrom, areaTo);
    }
}

int Agent::getLoc() const {
    return env->curr_states[id].location;
}

int Agent::getDir() const {
    return env->curr_states[id].orientation;
}

bool Agent::isNewGoal() const {
    if (env->goal_locations[id].empty()) {
        return goal == -1;
    }

    return goal != env->goal_locations[id].front().first;
}

std::vector<std::pair<int,int>> Agent::getNeighborsWithDist(int loc, int dir) {
    std::vector<std::pair<int,int>> neighbours;
    int candidates[4] {loc + 1, loc + env->cols, loc - 1, loc - env->cols};

    for (int i{0}; i < 4; ++i) {
        if (maputils->validateMove(loc, candidates[i])) {
            neighbours.emplace_back(std::make_pair(candidates[i], heuristic.abstractDist(candidates[i], i)));
            // neighbours.emplace_back(std::make_pair(candidates[i], heuristic.abstractDist(candidates[i], i) + abs(i-dir)%2));  // érdekes módon, a nem egyirányú pályán ha a forgásokat is figyelembe vesszük, akkor rosszabb eredmények lesznek
        }
    }

    if (loc == goal || env->goal_locations[id].empty()) { neighbours.emplace_back(std::make_pair(loc, 0)); } 
    else { neighbours.emplace_back(std::make_pair(loc, heuristic.abstractDist(loc, dir))); }  // this is the wait move, and it is needed e.g. when the agent is in a corridor and waitin is a better option than turning back

    return neighbours;
}

void Agent::calculateNeighborDists() {

    if (env->goal_locations[id].empty()) return; // this happens mainly at startup (for almost all agents!!!), and in this case we need neighbor dists in advance only if the agent is pushed away, but in this case we will compute neighbor dist on demand in nextLoc

    setArea();

    int loc {getLoc()};
    int candidates[4] {loc + 1, loc + env->cols, loc - 1, loc - env->cols};

    for (int i{0}; i < 4; ++i) {
        if (maputils->validateMove(loc, candidates[i])) {
            heuristic.abstractDist(candidates[i], i);
        }
    }

    heuristic.abstractDist(loc, getDir());  // this is the wait move
}

void Agent::initializeHeuristic(int areaFrom, int areaTo) {
    closedPerTask += heuristic.getClosedSize();
    heuristic.reset();

    if (areaFrom == areaTo) {
        nextArea = endArea;
        heuristic.initialize(getLoc(), getDir(), goal);
    }
    else {
        ++nextArea;
        heuristic.initialize(getLoc(), getDir(), *nextArea, maputils);
    }
}

#ifndef RRASTAR_H
#define RRASTAR_H

#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <list>
#include "RRA_star/RRAstarNode.h"
#include "map_utils/MapUtils.h"
#include "SharedEnv.h"

class RRAstar {
public:
    RRAstar(SharedEnvironment* _env, MapUtils* _maputils): env(_env), maputils(_maputils) { }
    ~RRAstar();

    void initialize(int start, int starDir, int goal);
    void initialize(int start, int starDir, int areaId, const MapUtils* maputils);

    void reset();
    bool isDistKnown(int loc, int dir) const;
    int getClosedSize() const { return closed.size() - areaSize; }
    int abstractDist(int loc, int dir);

private:
    SharedEnvironment* env;
    MapUtils* maputils;
    std::priority_queue<RRAstarNode*, std::vector<RRAstarNode*>, RRAstarNode::cmp> open;
    std::unordered_map<int, RRAstarNode*> closed;
    std::unordered_map<int, RRAstarNode*> allNodes;
    int start;
    int areaSize {0};

    bool resume(int loc, int dir);
    int getManhattanDist(int loc1, int loc2) const;
    std::list<std::pair<int,int>> getNeighbors(int location,int direction) const;
    std::list<std::pair<int,int>> getGoalNeighbors(int loc) const;

};

#endif // RRASTAR_H
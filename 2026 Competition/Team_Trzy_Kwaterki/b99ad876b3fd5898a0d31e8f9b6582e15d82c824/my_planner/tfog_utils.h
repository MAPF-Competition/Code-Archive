// FORK of default_planner/utils.h (utils/fork_tfog.py) — namespace TFOG, ours to modify.

#ifndef TFOG_utils_hpp
#define TFOG_utils_hpp

#include "tfog_Types.h"

namespace TFOG{
int get_d(int diff, const SharedEnvironment* env)  ;


bool validateMove(int loc, int loc2, const SharedEnvironment* env);

int manhattanDistance(int loc, int loc2,const SharedEnvironment* env);

void getNeighbors(const SharedEnvironment* env, std::vector<std::pair<int,int>>& neighbors, int location,int direction) ;

void getNeighbors_nowait(const SharedEnvironment* env, std::vector<std::pair<int,int>>& neighbors, int location,int direction) ;

void getNeighborLocs(const Neighbors* ns, std::vector<int>& neighbors, int location) ;

void getNeighborLocs(const Neighbors* ns, int neighbors[], int location) ;

bool is_large_map(const SharedEnvironment* env);
}

#endif
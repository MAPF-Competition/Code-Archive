
#ifndef utils_hpp
#define utils_hpp

#include "../DistOracle.h"
#include "Types.h"

namespace MyPlanner{
int get_d(int diff, const SharedEnvironment* env)  ;


bool validateMove(int loc, int loc2, const SharedEnvironment* env);

int manhattanDistance(int loc, int loc2,const SharedEnvironment* env);

// planner-side distance: ALT pays off only on huge maps (iron) where
// Manhattan is catastrophically wrong; on orz-scale maps the ~64x costlier
// queries starve the anytime Frank-Wolfe flow phase (measured -2.7%).
// PP_ALT=0 disables even the iron-scale ALT (server comb-v8 iron collapsed
// -61% — suspected the same query-cost starvation compounding over the
// server's long horizon; the knob isolates it).
inline int gated_dist(SharedEnvironment* env, int a, int b)
{
    static const bool pp_alt = [] {
        const char* s = getenv("PP_ALT");
        // default off since comb-v9: server comb-v8 iron collapsed -61% with
        // ALT queries in the flow phase; Manhattan restores default-planner
        // level throughput there (bos evidence: MyPlanner-on-Manhattan ==
        // default planner within noise)
        return s && atoi(s) != 0;
    }();
    if (pp_alt && (long)env->rows * env->cols > 2000000)
        return DistOracle::dist(env, a, b);
    return manhattanDistance(a, b, env);
}


void getNeighbors(const SharedEnvironment* env, std::vector<std::pair<int,int>>& neighbors, int location,int direction) ;

void getNeighbors_nowait(const SharedEnvironment* env, std::vector<std::pair<int,int>>& neighbors, int location,int direction) ;

void getNeighborLocs(const Neighbors* ns, std::vector<int>& neighbors, int location) ;

void getNeighborLocs(const Neighbors* ns, int neighbors[], int location) ;

bool is_large_map(const SharedEnvironment* env);
}

#endif
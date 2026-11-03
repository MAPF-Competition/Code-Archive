#ifndef RNG_H
#define RNG_H

#include <random>
#include <cstdlib>

namespace DefaultPlanner {

struct PlannerRNG {
    std::mt19937 pibt;
    std::mt19937 flow;
    std::mt19937 shuffle;

    void seed(unsigned int master_seed) {
        std::mt19937 master(master_seed);
        pibt.seed(master());
        flow.seed(master());
        shuffle.seed(master());
    }
};

extern PlannerRNG rng;

}
#endif

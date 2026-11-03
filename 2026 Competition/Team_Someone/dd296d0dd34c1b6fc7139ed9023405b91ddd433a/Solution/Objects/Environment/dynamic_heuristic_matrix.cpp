#include <Objects/Environment/dynamic_heuristic_matrix.hpp>

#include <Objects/Environment/heuristic_matrix.hpp>
#include <settings.hpp>

DynamicHeuristicMatrix::DynamicHeuristicMatrix(const Map & /*map*/, const Graph & /*graph*/) {
}

void DynamicHeuristicMatrix::update(SharedEnvironment & /*env*/, TimePoint /*end_time*/) {
}

uint32_t DynamicHeuristicMatrix::get(uint32_t source, uint32_t target) const {
    if (!target) {
        return INVALID_DIST;
    }
    return get_hm().get(source, target);
}

DynamicHeuristicMatrix &get_dhm() {
    static DynamicHeuristicMatrix dhm;
    return dhm;
}

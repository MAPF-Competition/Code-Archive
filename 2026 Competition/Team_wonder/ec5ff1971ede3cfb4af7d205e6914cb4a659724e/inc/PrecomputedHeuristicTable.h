#pragma once

#include "SharedEnv.h"

namespace PrecomputedHeuristicTable {

void initialize(SharedEnvironment* env);

bool available();

int get_distance(int source, int target);

}

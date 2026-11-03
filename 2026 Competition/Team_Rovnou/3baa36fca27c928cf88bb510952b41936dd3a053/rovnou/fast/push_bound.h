#pragma once
#include "../core/deadline.h"

namespace rovnou {

struct PushBound {
    WorkBudget budget;

    explicit PushBound(long long limit) : budget(limit) {}

    bool try_push() {
        return budget.consume(1);
    }
};

}  // namespace rovnou

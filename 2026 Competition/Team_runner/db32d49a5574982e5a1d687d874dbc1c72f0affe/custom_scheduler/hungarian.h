#pragma once

#include <limits>
#include <vector>

namespace Hungarian {

constexpr int INF = std::numeric_limits<int>::max() / 4;
constexpr int FORBID = INF / 2;
constexpr int UNWANTED = FORBID / 2;

std::vector<int> DoHungarian(const std::vector<std::vector<int>>& cost_matrix);

bool CheckIfAssignmentCorrect(const std::vector<std::vector<int>>& cost_matrix,
                              const std::vector<int>& assignment);

} // namespace Hungarian

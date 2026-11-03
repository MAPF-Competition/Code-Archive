//
// Created by take_ on 2025/11/24.
//

#ifndef LORR2024_SSFC_HSE_HUNGARIAN_HPP
#define LORR2024_SSFC_HSE_HUNGARIAN_HPP

#include <vector>

namespace HungarianHSE {

    const int INF = 20000000;
    const int FORBID = 10000000;
    const int UNWANTED = 100000;

    std::vector<int> DoHungarian(const std::vector<std::vector<int>> &a);

    bool CheckIfAssigmentCorrect(const std::vector<std::vector<int>> &a, const std::vector<int> &assigment);

}// namespace Hungarian


#endif //LORR2024_SSFC_HSE_HUNGARIAN_HPP
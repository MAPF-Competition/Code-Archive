#pragma once

#include <utils/assert.hpp>
#include <random>


namespace straple {

struct Randomizer {
    std::mt19937_64 generator;

public:
    Randomizer();

    explicit Randomizer(uint64_t seed);

    // uint64_t
    uint64_t get();

    // int64_t [left, right]
    int64_t get(int64_t left, int64_t right);
};

} // namespace straple

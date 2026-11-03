#include <utils/randomizer.hpp>



namespace straple {

Randomizer::Randomizer() : generator(42) {
}

Randomizer::Randomizer(uint64_t seed) : generator(seed) {
}

uint64_t Randomizer::get() {
    std::uniform_int_distribution<uint64_t> distrib;
    return distrib(generator);
}

int64_t Randomizer::get(int64_t left, int64_t right) {
    ASSERT(left <= right, 163, "invalid segment");
    std::uniform_int_distribution<int64_t> distrib(left, right);
    return distrib(generator);
}

} // namespace straple

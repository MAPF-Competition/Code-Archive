#include <utils/time.hpp>



namespace straple {

TimePoint get_now() {
    return std::chrono::steady_clock::now();
}

Timer::Timer() : start(get_now()) {
}

uint64_t Timer::get_ms() const {
    return std::chrono::duration_cast<Milliseconds>(get_now() - start).count();
}

uint64_t Timer::get_ns() const {
    return std::chrono::duration_cast<Nanoseconds>(get_now() - start).count();
}

void Timer::reset() {
    start = get_now();
}

}
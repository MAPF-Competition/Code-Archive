// C2 telemetry core -- library translation unit for telemetry/counters.h.
//
// All counter definitions are `inline` in the header so a framework-free unit
// test links as a single translation unit (`make -C atlas unit` compiles one
// .cpp with no library link step). This .cpp exists so:
//   * `make -C atlas standalone` archives a real object for the telemetry module
//     into build/libatlas.a as the library grows;
//   * the header is proven to compile stand-alone (self-contained includes).
// It intentionally adds no out-of-line symbol that a single-TU unit test would
// fail to resolve.
#include "telemetry/counters.h"

namespace atlas::telemetry {

// Compile-time self-check: the fixed counter vocabulary is non-empty and its
// backing array size matches the sentinel. A drifted enum would fail HERE.
static_assert(kCounterKeyCount > 0, "counter vocabulary must be non-empty");
static_assert(kCounterKeyCount == static_cast<std::size_t>(CounterKey::_count),
              "CounterArray size must equal the CounterKey sentinel");

}  // namespace atlas::telemetry

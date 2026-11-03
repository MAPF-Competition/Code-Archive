// C2 telemetry core -- library translation unit for telemetry/schema.h.
//
// The two conservation ledgers and the stream vocabulary are `inline` in the
// header so a framework-free unit test links as a single translation unit
// (`make -C atlas unit` compiles one .cpp with no library link step). This .cpp
// exists so `make -C atlas standalone` archives a real object for the telemetry
// module and so the header is proven to compile stand-alone. It intentionally
// adds no out-of-line symbol that a single-TU unit test would fail to resolve.
#include <type_traits>

#include "telemetry/schema.h"

namespace atlas::telemetry {

// Compile-time self-check: the two ledgers carry DIFFERENT units. If a future
// edit ever made a visit count comparable to a robot-tick count, this fails.
static_assert(!std::is_same<VisitCount, RobotTicks>::value,
              "the two conservation ledgers must not share a unit type");

}  // namespace atlas::telemetry

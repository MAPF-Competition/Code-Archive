#include "../../src/dp_fork/executor_stage_runtime.h"
#include "../../src/dp_fork/executor_stage_telemetry.h"

#include <cassert>
#include <cstdlib>
#include <cstring>

int main(int argc, char** argv) {
    if (argc > 2) return 2;
    const bool expect_enabled =
        argc == 2 && std::strcmp(argv[1], "on") == 0;
    if (argc == 2 && !expect_enabled &&
        std::strcmp(argv[1], "off") != 0) {
        return 2;
    }

    const char* environment_value = std::getenv(
        DPFork::ExecutorStageRuntime::kEnvironmentVariable);
    const bool enabled =
        DPFork::ExecutorStageRuntime::enabled_from_value(environment_value);
    assert(enabled == expect_enabled);
    assert(DPFork::ExecutorStageRuntime::should_use_stage_kernel(
               enabled, 0) == expect_enabled);
    assert(!DPFork::ExecutorStageRuntime::should_use_stage_kernel(enabled, 1));
    const auto before = DPFork::ExecutorStageTelemetry::snapshot();
    DPFork::ExecutorStageTelemetry::record_call();
    DPFork::ExecutorStageTelemetry::record_accepted();
    const auto after = DPFork::ExecutorStageTelemetry::snapshot();
    assert(after.calls == before.calls + 1);
    assert(after.accepted == before.accepted + 1);
    assert(after.fallbacks() == after.calls - after.accepted);
    return 0;
}

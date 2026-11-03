#include <cassert>
#include <string>

#include "../core/episode_config.h"
#include "../telemetry/counters.h"
#include "../telemetry/kpi.h"
#include "../telemetry/ledger.h"
#include "../telemetry/knobs_banner.h"

using namespace rovnou;

static void test_counter_registry_is_value_style() {
    const CounterRegistry empty;
    const CounterRegistry first = empty.increment("supply_required", 4);
    const CounterRegistry second = first.increment("supply_processed", 3);

    assert(empty.value("supply_required") == 0);
    assert(first.value("supply_required") == 4);
    assert(first.value("supply_processed") == 0);
    assert(second.value("supply_required") == 4);
    assert(second.value("supply_processed") == 3);

    const std::string line = second.to_json_line("[ROVNOU:CTR]");
    assert(line.find("[ROVNOU:CTR]") == 0);
    assert(line.find("\"supply_required\":4") != std::string::npos);
    assert(line.find("\"supply_processed\":3") != std::string::npos);
}

static void test_banner_and_kpi_schema_names_are_stable() {
    EpisodeConfig config;
    config.enabled = true;
    config.mode = EpisodeMode::kShadow;
    config.enable_mid = true;
    config.enable_fast = true;
    config.enable_window_layer = false;
    config.kstar_init = 1200;

    const std::string banner = KnobsBanner::render(config);
    assert(banner.find("[Knobs]") == 0);
    assert(banner.find("rovnou=on") != std::string::npos);
    assert(banner.find("mode=shadow") != std::string::npos);
    assert(banner.find("kstar_init=1200") != std::string::npos);

    CommitPipelineMetrics metrics;
    metrics.commit_cadence_ticks = 10.0F;
    metrics.staged_depth_p50 = 2.0F;
    metrics.staged_depth_mean = 2.5F;
    metrics.admission_per_tick = 4.0F;
    metrics.empty_queue_ticks = 3;

    const std::string json = metrics.to_json_line("[ROVNOU:KPI]");
    assert(json.find("\"commit_cadence_ticks\":10") != std::string::npos);
    assert(json.find("\"staged_depth_p50\":2") != std::string::npos);
    assert(json.find("\"admission_per_tick\":4") != std::string::npos);
    assert(json.find("\"empty_queue_ticks\":3") != std::string::npos);
}

static void test_agent_tick_ledger_sum_invariant() {
    const AgentTickLedger ledger = AgentTickLedger{}
                                       .with(WaitCode::kForward, 8)
                                       .with(WaitCode::kWaitPlan, 3)
                                       .with(WaitCode::kDelaySelf, 1);

    assert(AgentTickLedger{}.total() == 0);
    assert(ledger.total() == 12);
    assert(ledger.covers(/*fleet=*/3, /*ticks=*/4));
    assert(!ledger.covers(/*fleet=*/4, /*ticks=*/4));
    assert(std::string(AgentTickLedger::name(WaitCode::kWaitPlan)) ==
           "WAIT-PLAN");

    const std::string line = ledger.to_line("[ROVNOU:LEDGER]");
    assert(line.find("[ROVNOU:LEDGER] total=12") == 0);
    assert(line.find("FORWARD=8") != std::string::npos);
    assert(line.find("WAIT-PLAN=3") != std::string::npos);
}

int main() {
    test_counter_registry_is_value_style();
    test_banner_and_kpi_schema_names_are_stable();
    test_agent_tick_ledger_sum_invariant();
    return 0;
}

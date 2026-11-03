// Default executor baseline implementation.
//
// The planner returns multi-step intent. This executor stages a window of actions,
// predicts future states for the next planning snapshot, and emits GO/STOP commands
// every execution tick using a Temporal Dependency Graph (TPG).
//
// Reference:
//   Ma, H., Kumar, T. S., & Koenig, S. (2017). Multi-agent path finding with
//   delay probabilities. AAAI Conference on Artificial Intelligence, Vol. 31.

#include "default_executor.h"

#include <cstdlib>
#include <cstring>

#include <iostream>

#include "../DelayClock.h"
#include "SolverStats.h"
#include "a0_oracle_probe.h"
#include "adg_order.h"
#include "action_check.h"
#include "btpg_switch.h"
#include "btpg_detect.h"  // DepGraph + reversal_keeps_acyclic (BTPG v1 acyclicity)
#include "meter.h"
#include "qdepth_metrics.h"
#include <algorithm>
#include "traffic_signal.h"
#include "excess_pressure.h"
#include "anneal_exec.h"
#include "executor_execution_receipt.h"
#include "executor_snapshot_bridge.h"
#include "executor_stage_runtime.h"
#include "executor_stage_telemetry.h"
#include "ProfTimer.h"

namespace DPFork{

namespace ExecutorReceiptRuntime {

bool enabled() {
    return A0Oracle::executor_receipts_enabled(
        LorrProf::enabled(), AnnealExec::enabled(),
        A0Oracle::probe_config_from_env().config);
}

std::uint64_t& plan_generation() {
    static std::uint64_t generation = 0;
    return generation;
}

std::vector<ExecutorReceipt::CommandIntent>& pending_intents() {
    static std::vector<ExecutorReceipt::CommandIntent> intents;
    return intents;
}

ExecutorReceipt::AgentState receipt_state(const State& state) {
    return {state.location, state.orientation, state.counter.count};
}

std::pair<int, int> task_identity(
        const SharedEnvironment* env, int agent) {
    if (agent < 0 ||
        agent >= static_cast<int>(env->curr_task_schedule.size())) {
        return {-1, -1};
    }
    const int task_id = env->curr_task_schedule[agent];
    const auto task = env->task_pool.find(task_id);
    return task == env->task_pool.end()
        ? std::make_pair(task_id, -1)
        : std::make_pair(task_id, task->second.idx_next_loc);
}

void reset() {
    plan_generation() = 0;
    pending_intents().clear();
    ExecutorReceipt::execution_receipt_mailbox().reset();
}

void begin_plan_install() {
    if (!enabled()) return;
    const std::uint64_t generation = ++plan_generation();
    ExecutorReceipt::execution_receipt_mailbox()
        .publish_plan_generation(generation);
}

void observe_previous_commands(const SharedEnvironment* env) {
    if (!enabled()) return;
    const auto& pending = pending_intents();
    if (pending.size() != env->system_states.size()) {
        pending_intents().clear();
        return;
    }
    std::vector<ExecutorReceipt::ExecutionReceipt> receipts;
    receipts.reserve(pending.size());
    for (const ExecutorReceipt::CommandIntent& intent : pending) {
        const std::size_t agent = static_cast<std::size_t>(intent.agent);
        if (intent.agent < 0 || agent >= env->system_states.size()) continue;
        receipts.push_back(ExecutorReceipt::observe_execution(
            intent, env->system_timestep,
            receipt_state(env->system_states[agent])));
    }
    ExecutorReceipt::execution_receipt_mailbox().publish(
        std::move(receipts));
    pending_intents().clear();
}

void capture_commands(
        const SharedEnvironment* env,
        const std::vector<ExecutionCommand>& commands) {
    if (!enabled()) return;
    std::vector<ExecutorReceipt::CommandIntent> next;
    next.reserve(env->system_states.size());
    for (std::size_t agent = 0; agent < env->system_states.size(); ++agent) {
        const auto identity = task_identity(env, static_cast<int>(agent));
        const int action_code = agent < env->staged_actions.size() &&
                !env->staged_actions[agent].empty()
            ? static_cast<int>(env->staged_actions[agent].front())
            : ExecutorStage::kNoAction;
        const bool command_go = agent < commands.size() &&
            commands[agent] == ExecutionCommand::GO;
        next.push_back({plan_generation(), env->system_timestep,
                        static_cast<int>(agent), identity.first,
                        identity.second, action_code, command_go,
                        receipt_state(env->system_states[agent])});
    }
    pending_intents() = std::move(next);
}

}  // namespace ExecutorReceiptRuntime

    std::unordered_map<int, std::list<int>> tpg; //dependency graph for location visiting orders
    std::unordered_map<int, std::list<int>> temp_tpg; //temporary dependency graph for current timestep, used for process new plan

    vector<int> previous_locations; //record the previous locations of agents for tpg update
    vector<State> predicted_states;

    // the default process plan type is to keep a windoed actions to staged actions, window = min_planner_communication_time/simulator_time_limit, which means we will only execute the part of the plan that can be executed within the communication time limit.
    int window_size;
    bool first_execution = true;

    // Delay-aware execution (I1 of the high-delay plan). Two mechanisms:
    //  (a) the process_new_plan window sim models long-frozen agents as
    //      stationary, so predicted_states — the planner's entire world
    //      view next episode — carries their TRUE positions instead of
    //      phantom no-delay progress, and their followers' staged actions
    //      are truncated where they actually stand;
    //  (b) mcp may swap TPG visiting order past heads that are long-frozen
    //      when the target cell is physically empty, instead of stopping
    //      the whole chain for the duration of the freeze (measured: the
    //      executor STOP discipline owned 75-80% of the recoverable gap).
    // LORR_DELAY_AWARE=off reverts to byte-identical baseline behavior for
    // A/B attribution (unset in evaluation => ON).
    // DEFAULT OFF since the 2026-06-11 production incident: submission
    // 34e1bff (delay-aware ON, ship-checked only on random/maxCounter=3)
    // produced [Invalid Actions] on ALL 11 eval instances (total 25,255
    // vs 68,900 prior; fulfill-A collapsed to 3 tasks). The TPG bypass is
    // the only order-mutating mechanism and the prime suspect across the
    // untested maxCounter 3-10 x minComm 250-5000ms space. Re-enable via
    // LORR_DELAY_AWARE=on only after an invalid-action repro rig passes.
    // Diagnostic-only staging trace (PR-F2'). Cached: this is read on the
    // per-tick executor path, and a raw getenv there cost -42% once already.
    int stage_trace_level() {
        static const int v = [] {
            const char* p = std::getenv("LORR_STAGE_TRACE");
            return p != nullptr ? std::atoi(p) : 0;
        }();
        return v;
    }

    // Centre Little ledger (LORR_ROVNOU_HEAT). Runs on the shared per-tick
    // executor path, so BOTH lanes are measured with one definition. Cached:
    // a raw getenv here cost -42% once already.
    int heat_level() {
        static const int v = [] {
            const char* p = std::getenv("LORR_ROVNOU_HEAT");
            return p != nullptr ? std::atoi(p) : 0;
        }();
        return v;
    }

    bool delay_aware() {
        static const bool v = [] {
            const char* p = std::getenv("LORR_DELAY_AWARE");
            return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                    std::strcmp(p, "1") == 0);
        }();
        return v;
    }

    // LORR_PREDICT_HOLD (default OFF): clean-named gate for mechanism (a)
    // ALONE. At HEAD, delay_aware() has exactly one consumer -- the
    // frozen_sim_steps window-sim hold below -- because the order-mutating
    // (b) half was long since extracted to LORR_EXEC_BYPASS / LORR_BTPG_SWITCH.
    // (a) is ORDER-PRESERVING by construction (it only models a long-frozen
    // agent as stationary inside the predicted-state simulation; the TPG and
    // every staged action sequence are untouched), i.e. NOT the 2026-06-11
    // incident class -- but it inherited that incident's default-OFF stigma
    // by sharing the tainted knob name. This alias lets the safe half be
    // measured and (if positive) shipped without resurrecting the name.
    // Fixes the measured phantom-advance: with both gates off,
    // predicted_states advance delayed agents as if healthy (2.38% of
    // agent-ticks systematic planner-worldview error at iron-10k).
    bool predict_hold() {
        static const bool v = [] {
            const char* p = std::getenv("LORR_PREDICT_HOLD");
            return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                    std::strcmp(p, "1") == 0);
        }();
        return v;
    }

    // Safe congestion-bypass (the re-engineered I1, opt-in, DEFAULT OFF). A
    // FRESH knob, NOT the tainted LORR_DELAY_AWARE: that name's order-mutating
    // bypass caused the 2026-06-11 Invalid-Actions incident (see action_check.h
    // for the full root cause) and stays default-off for clean A/B attribution.
    //
    // WHY THIS IS THE FUNDAMENTAL LAG LEVER: the validated lag decomposition
    // found that in the competition's NORMAL delay regimes (p=0.0005-0.02),
    // ~50% of agent lag is CONGESTION-STOP -- the TPG froze a FOLLOWER behind a
    // head that is parked elsewhere, NOT an exogenous freeze of the follower
    // itself. The L6 bench measured a clairvoyant-safe executor bypass captures
    // ~95% of the recoverable GO-rate headroom. This knob turns that on.
    //
    // WHY IT IS PROVABLY SAFE (unlike the original): it does NOT mutate the TPG
    // visiting order. It emits a bypass GO ONLY when the resulting move is
    // PROVABLY vertex+edge+swap-safe THIS tick given every other agent's
    // already-committed command -- checked through the SAME ActionCheck the L6
    // bench audits (single source of truth, action_check.h). If the move would
    // create ANY conflict, it falls back to STOP (the safe default). So the
    // incident class (two agents into one cell, a head-on swap) is impossible
    // by construction, independent of the untested maxCounter 3-10 x minComm
    // 250-5000ms space the original bypass was never exercised on.
    bool exec_bypass() {
        static const bool v = [] {
            const char* p = std::getenv("LORR_EXEC_BYPASS");
            return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                    std::strcmp(p, "1") == 0);
        }();
        return v;
    }

    std::vector<int> frozen_sim_steps;  //per-agent frozen window steps for the sim
    ActionCheck::Board bypass_board;    //per-tick vertex/edge/swap reservation board

void execute_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    ExecutorReceiptRuntime::reset();
    window_size = (int)env->min_planner_communication_time / (env->action_time*env->max_counter) + 1; //calculate the window size based on the communication time limit and action execution time
    // Staging-depth override (LORR_EXEC_WINDOW, diagnostic, default = the formula).
    // The formula stages only ~window_size(=4) actions per plan install, and the
    // staging loop (:159) truncates DEEPER planner output -- so a planner-side
    // depth knob alone (LORR_NUM_STEPS) never reaches the executor, and agents
    // drain the 4-action queue before the next install (empty-queue idle = 17.2%
    // of agent-ticks on rand-A). This knob lets the staged buffer extend so the
    // empty-queue lever can be MEASURED jointly (planner depth x staging depth).
    // Unset => byte-identical to the shipped formula.
    if (const char* p = std::getenv("LORR_EXEC_WINDOW")) {
        int v = std::atoi(p);
        if (v > 0) window_size = v;
    }
    previous_locations.resize(env->num_of_agents, -1);
}

namespace {

std::vector<int> executor_causal_frozen_steps(SharedEnvironment* env) {
    std::vector<int> frozen_steps(
        static_cast<std::size_t>(env->num_of_agents), 0);
    if (!delay_aware() && !predict_hold()) return frozen_steps;
    const int ticks_per_step = std::max(1, env->max_counter);
    for (int agent = 0; agent < env->num_of_agents; ++agent) {
        if (!DelayClock::long_frozen(agent)) continue;
        const State& state = env->system_states[agent];
        const int remaining = DelayClock::expected_remaining(
            DelayClock::frozen_ticks(agent), state.delay.minDelay,
            state.delay.maxDelay);
        frozen_steps[static_cast<std::size_t>(agent)] = std::min(
            window_size, (remaining + ticks_per_step - 1) / ticks_per_step);
    }
    return frozen_steps;
}

void record_executor_causal_solver_stats(
        const ExecutorStage::KernelResult& result,
        const std::vector<int>& frozen_steps) {
    for (int broken : result.plan_broken) {
        if (broken != 0) SolverStats::inc(SolverStats::kPlanTailTruncated);
    }
    for (int frozen : frozen_steps) {
        if (frozen > 0) SolverStats::inc(SolverStats::kFrozenSimAgents);
    }
}

QDepth::Stats executor_causal_qdepth_stats(
        const std::vector<std::vector<Action>>& staged_actions,
        const ExecutorStage::KernelResult& result) {
    QDepth::Stats stats = QDepth::summarize_residual_depth(staged_actions);
    for (std::size_t agent = 0; agent < result.underrun_steps.size(); ++agent) {
        for (int step = 0; step < result.underrun_steps[agent]; ++step) {
            QDepth::record_underrun(stats, static_cast<int>(agent));
        }
    }
    return stats;
}

std::vector<std::vector<Action>> executor_causal_actions(
        const std::vector<std::vector<int>>& codes) {
    std::vector<std::vector<Action>> actions(codes.size());
    for (std::size_t agent = 0; agent < codes.size(); ++agent) {
        actions[agent].reserve(codes[agent].size());
        for (int action : codes[agent]) {
            actions[agent].push_back(static_cast<Action>(action));
        }
    }
    return actions;
}

std::vector<State> executor_causal_predicted_states(
        const SharedEnvironment* env,
        const std::vector<ExecutorStage::AgentState>& states) {
    std::vector<State> predicted = env->system_states;
    for (std::size_t agent = 0; agent < predicted.size(); ++agent) {
        predicted[agent].location = states[agent].location;
        predicted[agent].orientation = states[agent].orientation;
    }
    return predicted;
}

std::unordered_map<int, std::list<int>> executor_causal_tpg(
        const ExecutorStage::VisitOrder& visit_order) {
    std::unordered_map<int, std::list<int>> next;
    for (const auto& entry : visit_order) {
        next[entry.first] = std::list<int>(
            entry.second.begin(), entry.second.end());
    }
    return next;
}

bool execute_process_new_plan_executor_causal(
        Plan& plan_struct,
        std::vector<std::vector<Action>>& staged_actions,
        SharedEnvironment* env,
        std::vector<State>& output) {
    const std::vector<int> frozen_steps =
        executor_causal_frozen_steps(env);

    ExecutorStage::KernelInput input = ExecutorCausal::make_stage_input(
        env, staged_actions, window_size, predicted_states, tpg,
        frozen_steps);
    input.plan_action_codes = ExecutorCausal::action_codes(
        plan_struct.actions);
    const ExecutorStage::KernelResult result =
        ExecutorStage::stage_plan(std::move(input));
    if (!result.valid ||
        result.predicted_states.size() != env->system_states.size()) {
        return false;
    }

    const bool qdepth_on = QDepth::enabled();
    const QDepth::Stats qdepth_stats = qdepth_on
        ? executor_causal_qdepth_stats(staged_actions, result)
        : QDepth::Stats{};
    record_executor_causal_solver_stats(result, frozen_steps);

    previous_locations.resize(env->system_states.size());
    for (std::size_t agent = 0; agent < env->system_states.size(); ++agent) {
        previous_locations[agent] = env->system_states[agent].location;
    }
    staged_actions = executor_causal_actions(result.staged_action_codes);
    predicted_states = executor_causal_predicted_states(
        env, result.predicted_states);
    tpg = executor_causal_tpg(result.visit_order);
    frozen_sim_steps = frozen_steps;
    first_execution = false;
    if (qdepth_on) {
        QDepth::emit(std::cerr, env->system_timestep, qdepth_stats);
    }
    ExecutorCausal::publish_snapshot(
        env, staged_actions, window_size, predicted_states,
        tpg, frozen_sim_steps);
    output = predicted_states;
    return true;
}

}  // namespace

    vector<State> execute_process_new_plan(
        int sync_time_limit, Plan& plan_struct,
        vector<vector<Action>>& staged_actions, SharedEnvironment* env,
        bool use_stage_kernel)
    {
        ExecutorReceiptRuntime::begin_plan_install();
        if (ExecutorStageRuntime::should_use_stage_kernel(
                use_stage_kernel, stage_trace_level())) {
            ExecutorStageTelemetry::record_call();
            std::vector<State> result;
            if (execute_process_new_plan_executor_causal(
                    plan_struct, staged_actions, env, result)) {
                ExecutorStageTelemetry::record_accepted();
                return result;
            }
        }
        const bool qdepth_on = QDepth::enabled();
        QDepth::Stats qdepth_stats;
        if (qdepth_on) {
            qdepth_stats = QDepth::summarize_residual_depth(staged_actions);
        }

        // Default implementation: always append, update the predicted states based on moves
        if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    //Desync repair: the baseline NEVER resyncs predicted_states with
    //reality, so under planner timeouts (late-plan adoption) the phantom
    //positions drift from true ones and eventually walk into walls — an
    //A* started from a wall cell then exhausts and the run used to die.
    //When an agent has no staged actions left, prediction and reality must
    //coincide; resync. Also force-resync any prediction already poisoned
    //(inside an obstacle).
    for (int i = 0; i < env->num_of_agents; i++)
    {
        const int ploc = predicted_states[i].location;
        const bool poisoned = ploc < 0 ||
            ploc >= static_cast<int>(env->map.size()) || env->map[ploc] != 0;
        if (poisoned || staged_actions[i].empty())
        {
            if (poisoned) SolverStats::inc(SolverStats::kPredictResync);
            predicted_states[i] = env->system_states[i];
        }
    }

    if (first_execution)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (tpg.find(env->curr_states[i].location) == tpg.end())
            {
                tpg[env->curr_states[i].location].push_back(i);
            }
        }
        first_execution = false;
    }


    for (int i = 0; i < env->num_of_agents; i++)
    {
        previous_locations[i] = env->system_states[i].location; //for use of keep track of tpg in move function
    }

    auto curr_states = predicted_states;

    // PR-F2' staging trace: rovnou's planner returns FW for 20 agents on every
    // maze call while ZERO forward actions reach the simulator. The staged queue
    // is built HERE, from `predicted_states`, and a FW that walks into a wall
    // truncates the agent's whole tail. Record where each planned step0 dies.
    // LORR_STAGE_TRACE=N prints the first N offending agents per call.
    const int stage_trace = stage_trace_level();
    std::vector<int> prev_tail;
    if (stage_trace > 0) {
        prev_tail.resize(env->num_of_agents);
        for (int i = 0; i < env->num_of_agents; i++)
            prev_tail[i] = static_cast<int>(staged_actions[i].size());
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    //first apppend all actions and tpg location to window size
    std::vector<char> plan_broken(env->num_of_agents, 0); //stale plan walked into a wall
    for (int timestep = 0; timestep < plan[0].size() && timestep < window_size; timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
        {
            if (plan_broken[i]) continue;

            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;

            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                //A stale plan (late adoption after a planner timeout) can
                //phantom-walk into a wall; staging the rest would poison
                //predicted_states. Truncating the tail keeps the staged
                //queue a legal prefix.
                if (new_location < 0 ||
                    new_location >= static_cast<int>(env->map.size()) ||
                    env->map[new_location] != 0)
                {
                    plan_broken[i] = 1;
                    SolverStats::inc(SolverStats::kPlanTailTruncated);
                    continue;
                }
                tpg[new_location].push_back(i);
            }
            else if (plan[i][timestep] == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }
            // cout<<"agent "<<i<<" current prediceted state location from last iteration "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<endl;
            // cout<<"agent "<<i<<" action "<<(plan[i][timestep] == Action::FW ? "FW" : (plan[i][timestep] == Action::CR ? "CR" : (plan[i][timestep] == Action::CCR ? "CCR" : (plan[i][timestep] == Action::NA ? "NA" : "W"))))<<" new prediceted state location "<<new_location<<" orientation "<<new_orientation<<endl;
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;   
            curr_states[i].timestep+=1;

            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }

    if (stage_trace > 0)
    {
        int f0 = 0, staged_f = 0, broken = 0, tail_empty = 0, unchanged = 0;
        int printed = 0;
        for (int i = 0; i < env->num_of_agents; i++)
        {
            const bool p0_fw = !plan[i].empty() && plan[i][0] == Action::FW;
            const int nt = static_cast<int>(staged_actions[i].size());
            if (p0_fw) ++f0;
            if (plan_broken[i]) ++broken;
            if (nt == 0) ++tail_empty;
            if (nt == prev_tail[i]) ++unchanged;
            for (int k = prev_tail[i]; k < nt; k++)
                if (staged_actions[i][k] == Action::FW) ++staged_f;
            if (p0_fw && nt == prev_tail[i] && printed < stage_trace)
            {
                ++printed;
                std::cerr << "[ROVNOU:STAGE] agent=" << i
                          << " sys=" << env->system_states[i].location
                          << "/" << env->system_states[i].orientation
                          << " pred=" << predicted_states[i].location
                          << "/" << predicted_states[i].orientation
                          << " prev_tail=" << prev_tail[i]
                          << " plan0=FW broken=" << (int)plan_broken[i]
                          << " new_tail=" << nt
                          << " reason="
                          << (plan_broken[i] ? "wall_truncate" : "not_appended")
                          << std::endl;
            }
        }
        std::cerr << "[ROVNOU:STAGE-SUM] agents=" << env->num_of_agents
                  << " plan0_FW=" << f0
                  << " staged_FW_appended=" << staged_f
                  << " plan_broken=" << broken
                  << " tail_empty_after=" << tail_empty
                  << " tail_unchanged=" << unchanged
                  << " window=" << window_size
                  << " plan_len=" << plan[0].size() << std::endl;
    }

    //now run a mcp simulation for a windowed size, and obtain the actions.
    //Baseline assumed no delays; delay-aware mode models long-frozen agents
    //as stationary for their expected remaining freeze so predicted_states
    //(= the planner's next snapshot) reflects the real world and blocked
    //followers' staged actions are truncated at their true positions.
    vector<int> action_index(env->num_of_agents,0); //keep track of the next action index for each agent in the staged actions
    curr_states = env->system_states;
    temp_tpg.clear();

    frozen_sim_steps.assign(env->num_of_agents, 0);
    if (delay_aware() || predict_hold())
    {
        const int ticks_per_step = std::max(1, env->max_counter);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (!DelayClock::long_frozen(i)) continue;
            const int rem_ticks = DelayClock::expected_remaining(
                DelayClock::frozen_ticks(i),
                env->system_states[i].delay.minDelay,
                env->system_states[i].delay.maxDelay);
            frozen_sim_steps[i] = std::min(window_size,
                (rem_ticks + ticks_per_step - 1) / ticks_per_step);
            SolverStats::inc(SolverStats::kFrozenSimAgents);
        }
    }

    for (int t = 0; t < window_size; t++)
    {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (t < frozen_sim_steps[i]) //modeled as frozen: holds cell, consumes no action
            {
                curr_states[i].timestep++;
                continue;
            }

            if (staged_actions[i].size() <= action_index[i])//no action left to proceed
            {
                if (qdepth_on) QDepth::record_underrun(qdepth_stats, i);
                curr_states[i].timestep++;//treat as wait
                continue;
            }

            //simulate with mcp (no delay)
            Action curr_action = staged_actions[i][action_index[i]];
            int curr_location = curr_states[i].location;
            int curr_orientation = curr_states[i].orientation;
            int new_location = curr_location;
            int new_orientation = curr_orientation;
            // cout<<"agent "<<i<<" current prediceted state location from last iteration "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<endl;
            // cout<<"agent "<<i<<" action "<<(curr_action == Action::FW ? "FW" : (curr_action == Action::CR ? "CR" : (curr_action == Action::CCR ? "CCR" : (curr_action == Action::NA ? "NA" : "W"))))<<" current state location "<<curr_location<<" orientation "<<curr_orientation<<endl;

            assert(tpg[curr_location].front() == i);

            if (curr_action == Action::FW)
            {
                new_location = curr_location + moves[curr_orientation];
                assert(!tpg[new_location].empty());
                //empty-guard: the late-plan-adoption path (planner overran
                //its episode budget; CompetitionSystem adopts the stale
                //plan ticks later) can desync tpg — .front() on an empty
                //list is UB and segfaulted a release run. Treat as blocked.
                if (!tpg[new_location].empty() && tpg[new_location].front() == i)
                {
                    //you can go
                    action_index[i]++;
                }
                else
                {
                    new_location = curr_location; //cannot move because of the dependency, stay at the current location
                }
            }
            else if (curr_action == Action::CR)
            {
                new_orientation = (curr_orientation + 1) % 4;
                //you can go because it's just rotation
                action_index[i]++;
            }
            else if (curr_action == Action::CCR)
            {
                new_orientation = (curr_orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
                //you can go because it's just rotation
                action_index[i]++;
            }
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;   
        }
        //clear dependency
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (t == 0)
            {
                temp_tpg[pre_states[i].location].push_back(i);
                // cout<<"inserting "<<i<<" into tpg loc "<<pre_states[i].location<<endl;
            }

            if (pre_states[i].location != curr_states[i].location) //agent move
            {
                //insert location into temp tpg, and pop the current location from tpg
                assert(tpg[pre_states[i].location].front() == i);
                if (!tpg[pre_states[i].location].empty()) //empty-guard, see FW branch
                {
                    tpg[pre_states[i].location].pop_front();
                }
                temp_tpg[curr_states[i].location].push_back(i);
                // cout<<"inserting "<<i<<" into tpg loc "<<curr_states[i].location<<endl;
            }
        }
    }
    // PR-F2': the windowed MCP simulation decides what CAN execute; everything
    // else is deleted here. A plan whose moves are only realisable as a
    // simultaneous cycle (legal in PIBT, impossible for a sequential TPG) is
    // truncated to nothing -- the agent then STOPs on an empty queue and the
    // planner re-proposes the same move next call. That is the maze livelock.
    // Why was the tail deleted? The window simulation runs `window_size` ACTION
    // steps. An agent whose `action_index` never reached the window was BLOCKED
    // by the TPG; one that reached it simply ran out of window. The two demand
    // opposite fixes, so never report FW_deleted without this split.
    int trunc_agents = 0, trunc_actions = 0, trunc_fw = 0, kept_fw = 0;
    int trunc_blocked = 0, trunc_window = 0, fw_blocked = 0, fw_window = 0;
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (stage_trace > 0 && action_index[i] < (int)staged_actions[i].size())
        {
            const bool window_exhausted = action_index[i] >= window_size;
            int lost_fw = 0;
            for (size_t k = (size_t)action_index[i]; k < staged_actions[i].size(); k++)
                if (staged_actions[i][k] == Action::FW) ++lost_fw;
            if (window_exhausted) { ++trunc_window; fw_window += lost_fw; }
            else { ++trunc_blocked; fw_blocked += lost_fw; }
        }
        if (stage_trace > 0)
        {
            for (size_t k = 0; k < staged_actions[i].size(); k++)
            {
                if (staged_actions[i][k] != Action::FW) continue;
                if (k < static_cast<size_t>(action_index[i])) ++kept_fw;
                else ++trunc_fw;
            }
        }
        if (action_index[i] < staged_actions[i].size())
        {
            if (stage_trace > 0)
            {
                ++trunc_agents;
                trunc_actions += static_cast<int>(staged_actions[i].size()) -
                                 action_index[i];
            }
            staged_actions[i].resize(action_index[i]);//remove the actions that are not executed in the windowed simulation
            // cout<<"resizing staged actions for agent "<<i<<" to "<<action_index[i]<<endl;
        }
    }
    if (stage_trace > 0)
    {
        int empty_after = 0;
        for (int i = 0; i < env->num_of_agents; i++)
            if (staged_actions[i].empty()) ++empty_after;
        std::cerr << "[ROVNOU:TRUNC2] blocked_agents=" << trunc_blocked
                  << " window_agents=" << trunc_window
                  << " FW_lost_blocked=" << fw_blocked
                  << " FW_lost_window=" << fw_window << std::endl;
        std::cerr << "[ROVNOU:TRUNC] trunc_agents=" << trunc_agents
                  << " trunc_actions=" << trunc_actions
                  << " FW_kept=" << kept_fw << " FW_deleted=" << trunc_fw
                  << " empty_queue_after=" << empty_after << "/"
                  << env->num_of_agents << std::endl;
    }
    predicted_states = curr_states;
    tpg = temp_tpg;
    if (qdepth_on) {
        QDepth::emit(std::cerr, env->system_timestep, qdepth_stats);
    }
    if (AnnealExec::enabled() && stage_trace_level() == 0) {
        ExecutorCausal::publish_snapshot(
            env, staged_actions, window_size, predicted_states,
            tpg, frozen_sim_steps);
    }
    return predicted_states;
}

void execute_next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command, SharedEnvironment* env)
{
    ExecutorReceiptRuntime::observe_previous_commands(env);
    //update the tpg based on the current system states from last tick
    for (int i = 0; i < env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        // cout<<"tpg for agent "<<i<<" prev loc "<< prev_location<<" tpg first "<<tpg[prev_location].front()<<endl;
        assert(tpg[prev_location].front() == i);
        //empty-guard, see process_new_plan FW branch: .front() on an empty
        //list is UB in release builds.
        if (prev_location != curr_location && !tpg[prev_location].empty()
            && tpg[prev_location].front() == i)
        {
            //remove the agent from the previous location in tpg
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
        else if (prev_location != curr_location)
        {
            //desynced entry (late-plan adoption); resync our position record
            previous_locations[i] = curr_location;
        }
    }

    // PASS 1 (always): the byte-identical stock TPG GO/STOP decision per agent.
    // When LORR_EXEC_BYPASS is OFF this is the ONLY pass and the executor is
    // bit-for-bit the production baseline.
    for (int i = 0; i < env->system_states.size(); i++)
    {
        mcp(i, agent_command, env);
    }

    // CENTRE LITTLE LEDGER. L = lambda * W: the centre's density says nothing on
    // its own (dp_fork with fw_noprice has the LOWEST density and 45% of the
    // throughput). Split the dwell time W into the ticks that actually move an
    // agent and the ticks that do not.
    if (heat_level() > 0)
    {
        static bool init = false;
        static int r0, r1, c0, c1;
        static std::vector<char> was_in;
        static std::vector<int> enter_tick;
        static std::vector<std::int8_t> prev_ori;
        static long long agent_ticks = 0, move_ticks = 0, turn_ticks = 0;
        static long long stop_ticks = 0, empty_ticks = 0;
        static long long entries = 0, exits = 0, ori_changes = 0;
        static std::vector<int> dwells;
        if (!init)
        {
            r0 = env->rows / 3; r1 = env->rows - r0;
            c0 = env->cols / 3; c1 = env->cols - c0;
            was_in.assign(env->num_of_agents, 0);
            enter_tick.assign(env->num_of_agents, 0);
            prev_ori.assign(env->num_of_agents, -1);
            init = true;
        }
        const int t = env->system_timestep;
        for (int i = 0; i < env->num_of_agents; i++)
        {
            const int loc = env->system_states[i].location;
            const int r = loc / env->cols, c = loc % env->cols;
            const bool in = r >= r0 && r < r1 && c >= c0 && c < c1;
            if (in && !was_in[i]) { ++entries; enter_tick[i] = t; }
            if (!in && was_in[i]) { ++exits; dwells.push_back(t - enter_tick[i]); }
            was_in[i] = in ? 1 : 0;
            if (!in) { prev_ori[i] = env->system_states[i].orientation; continue; }
            ++agent_ticks;
            if (prev_ori[i] >= 0 && prev_ori[i] != env->system_states[i].orientation)
                ++ori_changes;
            prev_ori[i] = env->system_states[i].orientation;
            if (env->staged_actions[i].empty()) { ++empty_ticks; continue; }
            if (agent_command[i] == ExecutionCommand::STOP) { ++stop_ticks; continue; }
            const Action a = env->staged_actions[i].front();
            if (a == Action::FW) ++move_ticks;
            else if (a == Action::CR || a == Action::CCR) ++turn_ticks;
            else ++stop_ticks;
        }
        if (t > 0 && t % 500 == 0)
        {
            std::vector<int> d = dwells;
            std::sort(d.begin(), d.end());
            const auto pct = [&](int p) {
                return d.empty() ? 0 : d[(size_t)((long long)p * (d.size() - 1) / 100)];
            };
            std::cerr << "[HEAT:TICK] t=" << t
                      << " entries=" << entries << " exits=" << exits
                      << " agent_ticks=" << agent_ticks
                      << " W_mean=" << (exits > 0 ? (double)agent_ticks / exits : 0.0)
                      << " dwell_p50=" << pct(50) << " dwell_p90=" << pct(90)
                      << " move=" << move_ticks << " turn=" << turn_ticks
                      << " stop=" << stop_ticks << " empty=" << empty_ticks
                      << " move_frac="
                      << (agent_ticks > 0 ? (double)move_ticks / agent_ticks : 0.0)
                      << " ori_changes=" << ori_changes << std::endl;
        }
    }

    // PR-F2' GO/STOP classification. `tpg[cell]` is an append-only visit-order
    // queue: process_new_plan pushes every PLANNED forward target, but an entry
    // is only popped when the agent actually LEAVES a cell. A planner that
    // re-targets between calls therefore leaves abandoned intents at the FRONT
    // of cells it never enters, and every later agent wanting that cell is
    // STOPped forever. Classify each refused forward.
    if (stage_trace_level() > 0)
    {
        {
            int want = 0, go = 0, stop_stale = 0, stop_occupied = 0, stop_other = 0;
            long long tpg_entries = 0;
            for (const auto& kv : tpg) tpg_entries += (long long)kv.second.size();
            int moves[4] = {1, env->cols, -1, -env->cols};
            for (int i = 0; i < (int)env->system_states.size(); i++)
            {
                if (env->staged_actions[i].empty() ||
                    env->staged_actions[i].front() != Action::FW) continue;
                ++want;
                if (agent_command[i] == ExecutionCommand::GO) { ++go; continue; }
                const int next = env->system_states[i].location +
                                 moves[env->system_states[i].orientation];
                const auto it = tpg.find(next);
                if (it == tpg.end() || it->second.empty()) { ++stop_other; continue; }
                const int front = it->second.front();
                if (env->system_states[front].location == next) ++stop_occupied;
                else ++stop_stale;   // front agent is NOT there and never came
            }
            int e = 0, fF = 0, fC = 0, fR = 0, tail_sum = 0, has_fw_behind = 0;
            for (int i = 0; i < (int)env->system_states.size(); i++) {
                const auto& q = env->staged_actions[i];
                tail_sum += (int)q.size();
                if (q.empty()) { ++e; continue; }
                if (q.front() == Action::FW) ++fF;
                else if (q.front() == Action::CR) ++fR;
                else if (q.front() == Action::CCR) ++fC;
                for (size_t k = 1; k < q.size(); ++k)
                    if (q[k] == Action::FW) { ++has_fw_behind; break; }
            }
            std::cerr << "[ROVNOU:QUEUE] empty=" << e << " front_FW=" << fF
                      << " front_CR=" << fR << " front_CCR=" << fC
                      << " fw_behind_front=" << has_fw_behind
                      << " tail_sum=" << tail_sum << std::endl;
            std::cerr << "[ROVNOU:TPG] want_FW=" << want << " GO=" << go
                      << " STOP_stale_front=" << stop_stale
                      << " STOP_real_occupant=" << stop_occupied
                      << " STOP_other=" << stop_other
                      << " tpg_entries=" << tpg_entries << std::endl;
        }
    }

    // PASS M (junction inflow metering, LORR_METER, default OFF) — RAMP-METERED.
    // Downgrade a granted BOUNDARY forward GO to STOP when the agent would cross
    // into a region already at critical density, so the region keeps flowing
    // instead of collapsing into gridlock (traffic fundamental diagram). The
    // naive occ>=crit threshold self-LOCKED (a freeze is reachable with GO->STOP
    // alone), so the decision goes through Meter::RampMeter, which adds:
    //   C5 liveness   : an agent is force-admitted after max_hold consecutive
    //                   holds (bounded wait) -> no starvation freeze.
    //   C6 hysteresis : a region closes at occ >= hi*cap, opens at occ <= lo*cap.
    //   C7/C8         : only entry moves into a DIFFERENT, closed region.
    //   C9            : only at an action boundary (counter.count == 0); a
    //                   mid-action robot is never held (avoids edge-freeze).
    //   token bucket  : one waiter admitted per release ticks (throttle, not seal).
    // STOP-only => collision-safe (never adds a move => never an invalid action)
    // and never mutates the TPG. OFF (gate false) => byte-identical baseline.
    // Pure decision + safety contracts unit-tested: meter.h / ramp_meter_test /
    // meter_apply_test.
    if (Meter::enabled())
    {
        const int rows = env->rows, cols = env->cols, ncells = rows * cols;
        const int block = Meter::block_size();
        const Meter::Regions regions =
            Meter::configured_regions(rows, cols, block);
        const int nreg = regions.count;
        const int mc = std::max(1, env->max_counter);

        // Persistent across ticks (hysteresis state, per-agent hold streak,
        // region token clock). (Re)init when the map/fleet shape changes.
        static Meter::RampMeter g_ramp;
        static int meter_nreg = -1, meter_nag = -1, meter_rows = -1;
        static int meter_cols = -1, meter_block = -1, meter_tick = 0;
        if (meter_nreg != nreg || meter_nag != env->num_of_agents ||
            meter_rows != rows || meter_cols != cols || meter_block != block)
        {
            const int max_hold =
                Meter::max_hold_ticks() > 0 ? Meter::max_hold_ticks() : 3 * mc;
            const int release =
                Meter::release_ticks() > 0 ? Meter::release_ticks() : 2 * mc;
            g_ramp.begin(nreg, env->num_of_agents,
                         Meter::compute_region_capacity(env->map, regions),
                         Meter::hi_ratio(), Meter::lo_ratio(), max_hold, release);
            meter_nreg = nreg;
            meter_nag = env->num_of_agents;
            meter_rows = rows;
            meter_cols = cols;
            meter_block = block;
            meter_tick = 0;
        }

        std::vector<int> positions(env->num_of_agents);
        for (int i = 0; i < env->num_of_agents; i++)
            positions[i] = env->system_states[i].location;
        std::vector<int> region_occ =
            Meter::compute_region_occ(positions, regions);

        // Per-agent metered destination: the next cell of a BOUNDARY forward GO,
        // else -1 (rotation / wait / mid-action / no plan -> never metered).
        const int mmoves[4] = {1, cols, -1, -cols};
        std::vector<int> cmd(env->num_of_agents), next_fw(env->num_of_agents, -1);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            cmd[i] = agent_command[i] == ExecutionCommand::GO ? Meter::kGo
                                                              : Meter::kStop;
            if (agent_command[i] != ExecutionCommand::GO) continue;
            if (env->system_states[i].counter.count != 0) continue;  // C9
            if (env->staged_actions[i].empty() ||
                env->staged_actions[i].front() != Action::FW)
                continue;  // only FW crosses regions
            const int ori = env->system_states[i].orientation;
            if (ori < 0 || ori > 3) continue;
            const int nx = positions[i] + mmoves[ori];
            if (nx < 0 || nx >= ncells) continue;
            next_fw[i] = nx;
        }

        g_ramp.update_states(region_occ);  // C6: refresh open/closed states
        const int holds = Meter::apply_metering(cmd, positions, next_fw,
                                                region_occ, g_ramp, meter_tick,
                                                regions);
        for (int i = 0; i < env->num_of_agents; i++)
            if (cmd[i] == Meter::kStop &&
                agent_command[i] == ExecutionCommand::GO)
                agent_command[i] = ExecutionCommand::STOP;  // GO->STOP only

        ++meter_tick;
        static long long meter_calls = 0, meter_held = 0;
        meter_held += holds;
        if ((++meter_calls % 500) == 0)
            std::cerr << "[METER] calls=" << meter_calls
                      << " held_total=" << meter_held << " holds_this=" << holds
                      << " block=" << block << " hi=" << Meter::hi_ratio()
                      << " lo=" << Meter::lo_ratio()
                      << " focus=" << (regions.focused ? 1 : 0) << std::endl;
    }

    // PASS S (SENSOR) — UNIFIED TRAFFIC SIGNAL, redesigned (LORR_TRAFFIC, default
    // OFF). The executor measures ACTUAL congestion into the ExcessPressure
    // field: after PASS 1's stock GO/STOP, every agent that WANTED to move
    // forward but was held (a failed GO = real blocking, not the normal planned
    // flow that froze the first design) deposits pressure at its current cell;
    // the field decays each tick (EMA). The scheduler (C1) reads this as a
    // bounded penalty. This pass does NOT change any GO/STOP command — it only
    // observes — so it is collision-safe and, with the scheduler arm off, leaves
    // throughput byte-identical to baseline. The executor THROTTLE / priority
    // (C2/C3) is a SEPARATE pass added only after C1 clears its acceptance gate.
    if (TrafficSignal::enabled())
    {
        const int ncells = env->rows * env->cols;
        auto& pf = ExcessPressure::field();
        if (pf.size() != ncells) pf.begin(ncells);
        pf.decay(ExcessPressure::decay_keep());   // EMA: forget old congestion
        static long long traffic_obs = 0, traffic_calls = 0;
        long long obs_this = 0, n_stop = 0, n_stop_staged = 0, n_go = 0;
        for (int i = 0; i < (int)env->system_states.size(); i++)
        {
            const bool go = agent_command[i] == ExecutionCommand::GO;
            const bool staged = !env->staged_actions[i].empty();
            if (go) ++n_go;
            else { ++n_stop; if (staged) ++n_stop_staged; }
            // Real blocking = held (STOP) while it still has staged actions to
            // run (a plan it could not advance this tick). Empty staged = idle
            // (no task / done), which is NOT congestion, so it is excluded.
            if (go || !staged) continue;
            pf.observe(env->system_states[i].location, 1.0);
            ++traffic_obs;
            ++obs_this;
        }
        ++traffic_calls;
        if (traffic_calls <= 3 || (traffic_calls % 64) == 0)
            std::cerr << "[TRAFFIC] exec(sensor) calls=" << traffic_calls
                      << " GO=" << n_go << " STOP=" << n_stop
                      << " STOP+staged=" << n_stop_staged
                      << " obs_this=" << obs_this
                      << " failedGO_total=" << traffic_obs << std::endl;
    }

    // v2 (LORR_BTPG_V2) rides the same switch machinery: the ghost-class
    // (non-frozen, not-yet-arrived head) promotion with the fix-#2 distance
    // precondition enforced inside allow_safe_switch.
    const bool btpg_v2 = BTPG::v2_enabled();
    const bool btpg_switch_enabled = BTPG::enabled() || btpg_v2;
    if (!exec_bypass() && !btpg_switch_enabled) {
        ExecutorReceiptRuntime::capture_commands(env, agent_command);
        return;
    }

    // PASS 2 (safe congestion-bypass): recover the CONGESTION-STOP lag (~50% of
    // agent lag in normal delay regimes -- a follower STOPped behind a head that
    // is FROZEN elsewhere, not behind a real occupant). Re-engineered for
    // provable safety after the 2026-06-11 incident (see action_check.h and
    // exec_bypass()): the original mutated TPG visiting order and could let two
    // movers claim one cell or swap. THIS version mutates NOTHING; it seeds the
    // shared vertex/edge/swap board with PASS-1's committed move set, then flips
    // a STOPped follower to GO ONLY IF its move is provably conflict-free given
    // every committed command this tick. A flip that would conflict stays STOP.
    bypass_board.resize(env->rows * env->cols);
    bypass_board.reset();

    const int ncells = env->rows * env->cols;
    int moves[4] = {1, env->cols, -1, -env->cols};

    // Seed the board with PASS-1's commitments. Every agent ENDS this tick
    // either on its current cell (STOP / rotate / wait / blocked) or on its
    // forward cell (a granted stock FW GO). The bypass must collide with none.
    auto fw_target = [&](int i) -> int {
        const int loc = env->system_states[i].location;
        const int ori = env->system_states[i].orientation;
        if (ori < 0 || ori > 3) return -1;
        const int nx = loc + moves[ori];
        return (nx >= 0 && nx < ncells) ? nx : -1;
    };
    auto is_stock_fw_go = [&](int i) -> int {
        // Returns the forward target cell iff agent i was granted a stock FW
        // move in PASS 1 (GO command AND its front staged action is FW AND it
        // owns the TPG front of its forward cell); else -1.
        if (agent_command[i] != ExecutionCommand::GO) return -1;
        if (env->staged_actions[i].empty() ||
            env->staged_actions[i].front() != Action::FW)
            return -1;  // GO-in-place (rotation/wait): a stayer, handled below
        const int nx = fw_target(i);
        if (nx < 0) return -1;
        return (tpg[nx].empty() || tpg[nx].front() == i) ? nx : -1;
    };
    for (int i = 0; i < env->system_states.size(); i++)
    {
        const int loc = env->system_states[i].location;
        const int fwd = is_stock_fw_go(i);
        if (fwd >= 0)
            bypass_board.commit_move(i, loc, fwd);  // granted stock FW mover
        else
            bypass_board.commit_stay(i, loc);       // STOP / rotate / wait / held
    }

    // BTPG v1 acyclicity: build the agent-level dependency graph (Type-2 edges
    // a->b for consecutive a-ahead-of-b in a TPG queue) from every queue EXCEPT
    // the crossing being tested -- nx's edges are exactly the ones the reversal
    // flips, so excluding them is the "remaining edge set" the acyclicity
    // theorem checks (otherwise the direct head->...->i chain trivially refuses
    // every switch). Built per-candidate (v1; optimize via a per-episode build
    // + edge-cell tagging later). Only invoked on the BTPG path.
    auto build_dep_graph_excluding = [&](int skip_cell) {
        BTPG::DepGraph g;
        for (const auto& kv : tpg) {
            if (kv.first == skip_cell) continue;
            int prev = -1;
            for (int a : kv.second) { if (prev >= 0) g.add_edge(prev, a); prev = a; }
        }
        return g;
    };

    // [BTPGSCAN] funnel telemetry (LORR_BTPG_LOG, dev-only): counts where the
    // ghost-wait mass gets filtered before the safety gates — the v2 fires=15
    // vs ~96 ghost-waits/tick scarcity investigation.
    int scan_stop = 0, scan_nonfw = 0, scan_fw = 0, scan_qskip = 0,
        scan_frozen = 0, scan_v2ok = 0, scan_v2near = 0;

    // Consider only the agents PASS 1 left STOPped behind a queue head while
    // their own forward move is geometrically safe. Legacy LORR_EXEC_BYPASS
    // handles long-frozen heads. LORR_BTPG_SWITCH extends the same safety gate
    // to non-frozen stale temporal orders: a BTPG-style switchable edge.
    // In agent-id order so commits are deterministic; each granted switch
    // updates the board so subsequent followers see it.
    for (int i = 0; i < env->system_states.size(); i++)
    {
        if (agent_command[i] != ExecutionCommand::STOP) continue;
        scan_stop++;
        if (env->staged_actions[i].empty() ||
            env->staged_actions[i].front() != Action::FW)
        {
            scan_nonfw++;
            continue;
        }
        const int loc = env->system_states[i].location;
        const int nx = fw_target(i);
        if (nx < 0) continue;
        scan_fw++;

        // The head blocking us must be FROZEN (the congestion-stop signature:
        // we are queued behind an agent parked elsewhere, not behind a live
        // occupant or a mover that is about to vacate legally). If the queue
        // front is not long-frozen, this is normal in-order traffic -- leave it
        // to the stock discipline (no bypass).
        const std::list<int>& q = tpg[nx];
        if (q.empty()) { scan_qskip++; continue; }  // PASS 1 would have GO'd
        const int head = q.front();
        if (head == i) { scan_qskip++; continue; }  // we own it; PASS 1 GO'd
        const bool head_long_frozen = DelayClock::long_frozen(head);
        if (!head_long_frozen && !btpg_switch_enabled)
        {
            SolverStats::inc(SolverStats::kBypassRejected);
            continue;
        }

        // HARD SAFETY GATE (single source of truth = action_check.h, the same
        // checker the L6 bench audits): flip to GO only if the move is provably
        // safe given every committed command this tick. We use the GEOMETRIC
        // variant because the framework conflict model (ActionModelWithRotate,
        // agentSize up to 1.0) is box-swept, not point-based -- a pure
        // vertex/edge gate is necessary but NOT sufficient there and is exactly
        // what let the original bypass emit [Invalid Actions]. The geometric
        // gate forbids a bypass into any cell whose 3x3 neighbourhood holds
        // another committed motion, which can never admit a swept-box collision.
        bool move_safe =
            !bypass_board.would_move_conflict_geometric(i, loc, nx, env->cols);

        // BTPG v1 safety fields (adversarial-verify fixes #1, #3). promote moves
        // i to the front of tpg[nx], jumping every agent ahead of it (the queue
        // prefix before i; if i is not yet queued the loop collects the whole
        // queue, which promote then jumps). REFUSE unless i AND every jumped
        // agent are at an action boundary (counter==0 -- a mid-FW box protrudes,
        // voiding integer clearance) AND the reversal keeps the dependency graph
        // acyclic (no jumped agent reaches i over the non-nx edges => no
        // wait-cycle). Computed only on the BTPG path; the legacy exec_bypass
        // path ignores these fields (allow_safe_switch returns head_long_frozen).
        std::vector<int> jumped;
        bool at_boundary = (env->system_states[i].counter.count == 0);
        for (int m : q) {
            if (m == i) break;
            jumped.push_back(m);
            if (env->system_states[m].counter.count != 0) at_boundary = false;
        }
        // v2 no-worse precondition (fix #2): manhattan(head, nx) — a head
        // >= kV2MinHeadDist cells away needs >= 6 ticks (speed 1/3) to arrive,
        // longer than the promoted follower's transit of nx.
        int head_dist = 0;
        if (head >= 0 &&
            head < static_cast<int>(env->system_states.size())) {
            const int hl = env->system_states[head].location;
            const int cols = env->cols;
            head_dist = std::abs(hl / cols - nx / cols) +
                        std::abs(hl % cols - nx % cols);
        }
        const bool v2_candidate =
            btpg_v2 && !head_long_frozen && head_dist >= BTPG::kV2MinHeadDist;
        if (head_long_frozen) scan_frozen++;
        else if (head_dist >= BTPG::kV2MinHeadDist) scan_v2ok++;
        else scan_v2near++;
        // v2 ghost gate: the blanket Chebyshev-1 veto is ~always true in
        // traffic ([BTPGCAND] measured geom=0 on 100% of 4,180 candidates =
        // PASS 2 structurally inert). For unit grid-aligned boxes a mover's
        // sweep never leaves its {from,to} cell pair, so a SUFFICIENT precise
        // condition is: point vertex/edge rule passes AND nx is physically
        // unoccupied (a departing vacator keeps location==nx until its action
        // completes, so this also excludes mid-departure overlap) AND no other
        // agent is entering nx this tick (granted-GO or mid-action with FW
        // target nx). Applied to v2 candidates only; v1/legacy keep the old
        // geometric gate unchanged.
        if (!move_safe && v2_candidate &&
            !bypass_board.would_move_conflict(i, loc, nx)) {
            bool nx_clear = true;
            for (int m = 0;
                 m < static_cast<int>(env->system_states.size()) && nx_clear;
                 m++) {
                if (m == i) continue;
                if (env->system_states[m].location == nx) nx_clear = false;
                else if ((env->system_states[m].counter.count != 0 ||
                          agent_command[m] == ExecutionCommand::GO) &&
                         !env->staged_actions[m].empty() &&
                         env->staged_actions[m].front() == Action::FW &&
                         fw_target(m) == nx)
                    nx_clear = false;
            }
            move_safe = nx_clear;
        }
        // Overhead fix: the O(cells) dep-graph build runs ONLY after the cheap
        // gates (frozen head + boundary + geom) pass, so the inert case (no
        // fireable candidate) costs ~0 instead of a graph build per candidate
        // (the -22% moderate-delay overhead when fires=0).
        bool reversal_acyclic = false;
        if (btpg_switch_enabled && (head_long_frozen || v2_candidate) &&
            at_boundary && move_safe)
            reversal_acyclic = BTPG::reversal_keeps_acyclic(
                build_dep_graph_excluding(nx), i, jumped);

        // Reject-reason telemetry (LORR_BTPG_LOG): log every FROZEN-head candidate
        // and its gate bits so a non-tickdump run can see WHY fires=0 -- scope
        // (no [BTPGCAND] lines => no frozen-head candidate reaches here) vs gate
        // (lines with boundary=0 / geom=0 / acyclic=0 => a specific gate refuses).
        if (btpg_switch_enabled && (head_long_frozen || v2_candidate) &&
            std::getenv("LORR_BTPG_LOG"))
            std::cerr << "[BTPGCAND] boundary=" << (at_boundary ? 1 : 0)
                      << " geom=" << (move_safe ? 1 : 0)
                      << " acyclic=" << (reversal_acyclic ? 1 : 0)
                      << " jumped=" << jumped.size()
                      << " v2=" << (v2_candidate ? 1 : 0)
                      << " hdist=" << head_dist << std::endl;

        if (!BTPG::allow_safe_switch(BTPG::SwitchContext{
                i, q.empty(), head, head_long_frozen, btpg_switch_enabled,
                move_safe, at_boundary, reversal_acyclic, btpg_v2, head_dist}))
        {
            SolverStats::inc(SolverStats::kBypassRejected);
            continue;
        }

        // Provably safe TO MOVE THIS TICK. Record on the board so later
        // followers trail us into loc but never collide on nx.
        bypass_board.commit_move(i, loc, nx);
        agent_command[i] = ExecutionCommand::GO;

        // TPG CONSISTENCY (the half the original bypass got right but applied
        // WITHOUT the safety gate above, hence the incident): once we physically
        // enter nx we ARE its occupant, so we must become its TPG queue FRONT --
        // otherwise next tick the still-queued frozen head (which planned to
        // visit nx) would see itself as nx's front and GO into the cell WE now
        // occupy, a vertex conflict that bit hardest at maxCounter=1 (the action
        // completes in one tick, so the desync surfaces immediately). We are
        // currently queued BEHIND the frozen head in nx's queue; lift our entry
        // to the front. This preserves the invariant "a cell's physical occupant
        // is its queue front" -- the frozen head now correctly waits for US to
        // vacate nx, exactly as a normal in-order follower would. The geometric
        // gate guarantees the entry move itself is conflict-free; this promotion
        // guarantees every SUBSEQUENT tick's stock decision stays conflict-free.
        {
            std::list<int>& qn = tpg[nx];
            BTPG::promote_visit_to_front(qn, i);
        }
        SolverStats::inc(SolverStats::kBypassFired);
        // Engagement telemetry (LORR_BTPG_LOG): kBypassFired is compile-gated by
        // ENABLE_TICK_DUMP (no-op in the normal build), so this opt-in cerr lets
        // a non-tickdump A/B confirm BTPG actually fires + how often, per delay.
        if (std::getenv("LORR_BTPG_LOG"))
            std::cerr << "[BTPGFIRE] agent=" << i << " cell=" << nx
                      << " head=" << head
                      << " frozen=" << (head_long_frozen ? 1 : 0)
                      << " jumped=" << jumped.size()
                      << " btpg=" << (btpg_switch_enabled ? 1 : 0) << std::endl;
    }
    if (std::getenv("LORR_BTPG_LOG"))
        std::cerr << "[BTPGSCAN] stop=" << scan_stop << " nonfw=" << scan_nonfw
                  << " fw=" << scan_fw << " qskip=" << scan_qskip
                  << " frozen=" << scan_frozen << " v2ok=" << scan_v2ok
                  << " v2near=" << scan_v2near << std::endl;
    if (AnnealExec::enabled() && stage_trace_level() == 0) {
        ExecutorCausal::publish_snapshot(
            env, env->staged_actions, window_size, predicted_states,
            tpg, frozen_sim_steps);
    }
    ExecutorReceiptRuntime::capture_commands(env, agent_command);
}

bool mcp(int agent_id, std::vector<ExecutionCommand> & agent_command, SharedEnvironment* env)
{
    // cout<<"mcp for "<<agent_id<<endl;
    if (env->staged_actions[agent_id].empty())
    {
        //no action, just stop and wait for the next plan, no tpg order clear
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW)
    {
        //try to go but still stay at current location because it's not move forward, no tpg order clear
        agent_command[agent_id] = ExecutionCommand::GO;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        int next_location = curr_location + moves[curr_orientation];

        if (ADG::can_go_for_front_action(true, true, tpg, next_location,
                                         agent_id))
        {
            //try to go and can go, clear the tpg order
            agent_command[agent_id] = ExecutionCommand::GO;

            // cout<<"mcp true, agent "<<agent_id<<" decided to move to "<<next_location<<endl;
            return true;
        }
        else
        {
            //the blocking agent cannot go, so we cannot go. The safe
            //congestion-bypass (LORR_EXEC_BYPASS) is applied as a SEPARATE,
            //order-non-mutating PASS 2 in execute_next_command -- never here,
            //so this strict stock decision stays byte-identical to baseline.
            agent_command[agent_id] = ExecutionCommand::STOP;
            return false;
        }
    }

}


}
